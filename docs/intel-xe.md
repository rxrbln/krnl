# Intel Xe-LP discrete (DG1) driver: design notes

Design notes for the krnl `intel-xe` driver (`gpu/drivers/intel-xe`). The DG1 has no option ROM with a GOP
driver, so the driver performs a full display cold init. Battlemage (Xe2 / BMG) bring-up differences are in
[Battlemage (Xe2_HPG)](#battlemage-xe2_hpg) below.

Citations point at the read-only reference trees:

| Prefix | Tree |
|---|---|
| `D/` | Linux 7.2.10 `drivers/gpu/drm/i915/display` |
| `L/` | Linux 7.2.10 `drivers/gpu/drm/i915` |
| `XE/` | Linux 7.2.10 `drivers/gpu/drm/xe` |
| `M/` | Mesa `src/intel` |

Intel's own manuals for the DG1 are public: "Volume 2d" and the like are the files of https://www.x.org/docs/intel/DG1/. They
decide where they differ from the trees above.

This file started as `docs/intel-dg1.md` from the krnl-gpu-pipe worktree (requirements review). The sections
below replace its phase plan.

## Platform

- **PCI IDs:** 8086:4905–4909 (`include/drm/intel/pciids.h:650-655`). 4905 is Iris Xe MAX, 4907 is SG1, 4908 is the desktop DG1.
- **Configuration:** GEN12 + DGFX, graphics 12.10, display version 12. No LLC, local memory (LMEM), 47-bit PPGTT.
- **Engines:** RCS0, BCS0, VCS0, VCS2, VECS0 (`L/i915_pci.c:631-671`).
- **xe driver:** lists DG1 only behind force_probe (`XE/xe_pci.c:288-300`).
- **Firmware** (present in `/lib/firmware/i915`, none loaded by this driver):

  | Blob | Version | Needed for |
  |---|---|---|
  | `dg1_dmc_ver2_02.bin` | DMC 2.02 | Display DC states / runtime PM only (`D/intel_dmc.c:1373-1384`) |
  | `dg1_guc_70.bin` | 70.49.4 | GuC submission only |
  | `dg1_huc.bin` | 7.9.3 | Media only |

- **Submission:** i915 defaults DG1 to GuC (`L/gt/uc/intel_uc.c:33-52`); `enable_guc=0` gives execlists
  (`L/gt/intel_engine_cs.c:1496-1501`). krnl uses execlists, with no firmware.

## Step 1: cold-init feasibility

### (a) LMEM training and `GU_CNTL.LMEM_INIT`

- **Who trains LMEM:** the card's boot firmware, not the host. i915 (`L/intel_uncore.c:2541-2551`) states:
  "The boot firmware initializes local memory and assesses its health. If memory training fails, the punit
  will have been instructed to keep the GT powered down". i915 then probes `GU_CNTL` 0x101010 bit 7
  `LMEM_INIT` and fails with `-ENODEV` when it is clear.
- xe does the same: `xe_device.c:718-730` (`assert_lmem_ready`).
- **Ordering:** xe waits for pcode uncore init *before* that check, because "Until done, any MMIO or lmem
  access from the driver will be blocked" (`XE/xe_device.c:790-818`).
- **Host trigger:** none exists in i915, xe, or Mesa. No register, mailbox command or firmware interface
  starts LMEM training from the host. The on-card SPI flash holds DESCRIPTOR, GSC, PADDING, OptionROM and
  DAM regions (`XE/xe_nvm.c:28-34`). The GSC firmware runs from that flash at power-on, independent of the host.
- **Result:** cold init of LMEM is **not** a driver task. When `LMEM_INIT` is clear, the card is unusable
  for any driver.
- **What the driver does:** logs the raw GSC HECI2 `FWSTS1`/`FWSTS2` (`0x259000 + 0xc40/0xc48`,
  `L/i915_reg.h:271-299`) for diagnosis, and returns no FbDev, so gpu-srv falls back to another display.
  The FWSTS bit meanings are firmware-defined and not documented in the references.
- The survivability `BOOT_STATUS` (`PCODE_SCRATCH0` 0x138320) applies to BMG and later only
  (`XE/xe_survivability_mode.c:377`); it is not used.
- **Open question (outside the references, unverified):** desktop DG1 boards are reported to need specific
  host BIOS support. Whether a given board/BIOS combination brings LMEM up must be checked on hardware
  (see the bring-up checklist).

### (b) pcode handshakes

| Handshake | Mandatory | Source | Driver |
|---|---|---|---|
| Mailbox idle (`GEN6_PCODE_MAILBOX` 0x138124 bit 31 clear), then `DG1_PCODE_STATUS` (0x7e) request `DG1_UNCORE_GET_INIT_STATUS` (0) until reply bit 0 is set | **yes**, DGFX only. i915 probe fails without it (10 s budget, then 180 s) | `L/intel_pcode.c:210-243`, called at `L/i915_driver.c:446-457, 569` | `pcode_wait_init()`, 10 s |
| `FORCEWAKE_MT` (0xa188) must not read all ones within 2 s | yes (MMIO sanity) | `L/intel_uncore.c:2501-2526` | `mmio_alive()` |
| CDCLK change: `SKL_PCODE_CDCLK_CONTROL` (0x7) request `PREPARE` (0x3) until reply 1 (3 ms), then the voltage level | yes, for any CDCLK change | `D/intel_cdclk.c:1873-2310` | `cdclk_set()` |
| WM latency: `GEN9_PCODE_READ_MEM_LATENCY` (0x6), data 0 / 1 for levels 0-3 / 4-7 | needed for correct watermarks | `D/skl_watermark.c:3274-3305` | `wm_read_latency()` |
| SAGV block time: 0x23 | optional; failure means "SAGV not controlled" | `D/skl_watermark.c:106-133` | `wm_read_latency()` |
| DRAM info (0xd) and QGV point masking (0xe) | optional for one pipe, see (c) | `D/intel_dram.c:681-757`, `D/intel_bw.c:182-208` | not implemented |

The mailbox protocol (`__snb_pcode_rw`, `L/intel_pcode.c:60-97`): write `DATA` 0x138128 and `DATA1`
0x13812c, write `MAILBOX = READY | cmd`, wait for `READY` to clear, and read the status from the low byte.

### (c) Display without VBT and GOP

- **VBT source:** i915 looks for a VBT in a firmware file, then the OpRegion, then **on DGFX the SPI flash through
  MMIO**, then the PCI ROM (`D/intel_bios.c:3226-3249`). The SPI read needs no option ROM to run
  (`D/intel_rom.c:32-66`, `D/intel_oprom_regs.h:7-13`):
  1. Write `SPI_STATIC_REGIONS` (0x102090) & 0xff to `PRIMARY_SPI_REGIONID` (0x102084).
  2. Take the base from `OROM_OFFSET` (0x1020c0) bits 20:16.
  3. For each dword, write `PRIMARY_SPI_ADDRESS` (0x102080), then read `PRIMARY_SPI_TRIGGER` (0x102040).
  4. Search the 2 MiB window for `$VBT`.

  **Not implemented yet.** The driver does not depend on a VBT: outputs are found by probing.
- **i915 behaviour with no VBT** (`D/intel_bios.c:3016-3070`, `2383-2425`):
  - Port A becomes eDP only.
  - TC1's fake child decodes as PORT_TC2.
  - TC2 is dropped.

  This is i915's choice for a missing VBT and is not usable for a desktop card. The krnl driver instead
  probes every port.
- **Port map** (`D/intel_display_device.c:1047-1057`, `D/intel_display.c:1817-1882`): all four PHYs are
  combo PHYs.

  | Port | PHY | Combo PHY base | DPLL pair | GMBUS pin | HPD pin | AUX channel |
  |---|---|---|---|---|---|---|
  | A (0) | A | 0x162000 | 0/1 | 1 | 0 | A |
  | B (1) | B | 0x6c000 | 0/1 | 2 | 1 | B |
  | TC1 (3) | C | 0x160000 | 2/3 | 3 | 2 | USBC1 |
  | TC2 (4) | D | 0x161000 | 2/3 | 4 | 3 | USBC2 |

  Sources for the defaults:
  - GMBUS pin: `dg1_encoder_to_ddc_pin` = phy + 1 (`D/intel_hdmi.c:2942-2945`).
  - GMBUS pins: `gmbus_pins_dg1` (`D/intel_gmbus.c:127-132`).
  - AUX channel: `default_aux_ch` (`D/intel_dp_aux.c:855-864`).
  - Power well indices equal the port number (`D/intel_display_regs.h:2426-2449`).
- **Output detection** (`display.cc`):
  1. Enable the port's AUX power well and read DPCD 0x000-0x00f. A non-zero revision and link rate mean
     a DP sink; its EDID is read over I2C-over-AUX.
  2. Otherwise read the EDID through GMBUS on the port's pin. An EDID with an HDMI vendor block means HDMI,
     otherwise DVI.
  3. HPD live state (`SDEISR`) is only logged, because the HPD inversion for DG1 (`SOUTH_CHICKEN1`) is
     normally set from the VBT and the driver forces it on (`D/intel_hotplug_irq.c:882-903`).
  4. The first port with a sink is driven, preferring one with a valid EDID.
  5. Without a sink the GPU still works, on a framebuffer of 1920x1080 that nobody sees. Setting a mode looks for a
     monitor again: `echo mode 1920 1080 > /dev/fb0/ctl`.
- **Cold init sequence** (`disp_core.cc`), following `icl_display_core_init`
  (`D/intel_display_power.c:1654-1733`):
  1. Check the fuses: `GU_CNTL_PROTECTED` bit 9 (display present) and `SKL_DFSM` bit 30 (pipe A fused off).
  2. Write `PCH_RAWCLK_FREQ`.
  3. Turn DC states off; no DMC is loaded.
  4. Set `NDE_RSTWRN_OPT` bit 4 (PCH reset handshake).
  5. Combo PHY init for PHY A-D (procmon tables).
  6. Enable PW1 with the PG0/PG1 fuse waits.
  7. Read the CDCLK reference from `DSSM`. Program the CDCLK PLL and `CDCLK_CTL` with the pcode handshake.
  8. DBUF tracker and both slices.
  9. `MBUS_ABOX0-2`.
  10. `BW_BUDDY` disabled.
  11. Wa_14011508470.
  12. Enable PW2-PW5.
  13. Take over BIOS power well requests.
  14. Wa_14013723622 and Wa_14010480278.
  15. Disable VGA.
- **Modeset** (`modeset.cc`), following `hsw_crtc_enable` and `intel_ddi_enable` (`D/intel_display.c:1649-1735`,
  `D/intel_ddi.c:2738-2900, 2980-3120, 3404-3557`):
  1. CDCLK ≥ pixel rate / 2 (voltage level ≥ 2 above a 594 MHz port clock).
  2. DPLL: WRPLL dividers for HDMI, table dividers for DP.
  3. `DPCLKA` clock routing.
  4. DDI IO power well.
  5. `TRANS_CLK_SEL`.
  6. DP only: `TRANS_DDI_FUNC_CTL` without enable, then link training.
  7. `PIPESRC`, `PIPE_MISC`, DP M/N.
  8. Transcoder timings and `TRANSCONF`.
  9. Pipe scalers off.
  10. `WM_LINETIME` and `PIPE_CHICKEN`.
  11. `TRANS_DDI_FUNC_CTL` with enable, then `TRANSCONF` enable.
  12. HDMI only: signal levels, lanes, `DDI_BUF_CTL`.
  13. `PIPE_MBUS_DBOX_CTL`.
- **Planes:**
  - Universal plane 1 scans out XRGB8888 linear from the GGTT address of the framebuffer pool. The DDB is
    split between the plane and a cursor reservation (32 blocks or the 256-wide cursor need).
  - Watermarks use the i915 method1/method2 selection with the pcode latencies and WaWmMemoryReadLatency.
  - Disabled levels copy the level below (Wa_14012656716).
  - Level 0 uses the SAGV watermark (latency + block time) when it fits, as i915 does when SAGV may stay enabled.
  - Transition watermarks stay off because IPC is not enabled.
- **DP:** the DG1 source rates go up to 810 MHz (`D/intel_dp.c:626-633`). An external DP sink only takes the
  DPCD max-rate ladder 162/270/540/810 MHz (`intel_dp_set_dpcd_sink_rates()`); the intermediate rates are eDP
  only. The driver picks the lowest rate × lanes with enough bandwidth (`drm_dp_bw_overhead`), then trains:
  1. TPS1 clock recovery.
  2. TPS2/3/4 channel equalization (`DisplayPort 1.4 §3.5.1.2`).
  3. On failure, it moves to the next higher rate.
- **HDMI:**
  - TMDS is limited to 340 MHz, because SCDC scrambling is not implemented.
  - DVI sinks are limited to 165 MHz (`D/intel_hdmi.c:1861-1884`).
  - No AVI infoframes are sent.
  - The HDMI buffer level is the i915 default entry 6.
- **Not implemented:**
  - VBT parsing.
  - GMBUS bit-banging fallback.
  - HDMI 2.0 scrambling.
  - Audio.
  - Infoframes.
  - Multiple pipes.
  - Port sync.
  - DSC/FEC.
  - DMC/DC states.
  - QGV/SAGV masking via pcode 0xe.

## Design

### Memory (`mem.cc`)

- **LMEM layout:** LMEM is `[0, GSMBASE)` (`L/gt/intel_region_lmem.c:228-254`). `[0, 1 MiB)` is reserved
  (`:153-185`). Stolen DSM starts at `DSMBASE & ~(1 MiB - 1)` and is kept out of the heaps
  (`L/gem/i915_gem_stolen.c:930-992`).
- **Two heaps:**
  - CPU-visible `[1 MiB, min(BAR2 window, usable end))`;
  - GPU-only `[BAR2 window, usable end)`.

  Both are sized at runtime.
- **GGTT:**
  - PTEs live in the upper half of BAR0 (mapped UC). Each PTE is `addr | LM (bit 1) | present`
    (`L/gt/intel_ggtt.c:281-291, 1181-1215`).
  - All PTEs start at a zeroed scratch page. Offset 0 and the last page are never handed out
    (`:861-958`).
  - On DG1 without GuC, i915 performs no GGTT invalidation (`:217-230`); a read of the GSM posts the writes.
- **Framebuffer pool:** a single CPU-visible pool, linearly mapped in the GGTT, is exposed as
  `FbDev::pixels` / `vram_bytes`. Its size is min(CPU-visible LMEM, GGTT) minus a driver reserve.
  Hook offsets are offsets into this pool. Scanout flips write `PLANE_SURF` = pool GGTT address + offset
  (4 KiB aligned).
- Every GGTT mapping is recorded, so the blitter PPGTT can mirror it (GPU VA = GGTT address).

### Forcewake and pcode (`uncore.cc`)

- **Tables:** the Gen12 forcewake range table and the shadowed register list are generated from `L/intel_uncore.c`
  (`xegen`).
- **Reset:** `fw_clear(0xefff)` with no ack wait (WaRsClearFWBitsAtReset, `:139-151`).
- **Get:** follows `fw_domains_get_with_fallback`, including the 10-pass fallback-bit loop (`:214-339`).
- The pcode helpers follow `L/intel_pcode.c`.

### Blitter (`blt.cc`, phase 2)

- **Submission:** execlists on BCS0 (`0x22000`), no GuC.
- **PPGTT:** 4-level, page tables in LMEM.
  - PTE = `addr | LM (bit 11) | PAT3 (UC, bits 3|4) | RW | P`; PDE = `addr | RW | P`, as i915 does
    (`L/gt/gen8_ppgtt.c:19-86`).
  - The GPU VA equals the GGTT address, so the pool offsets of every hook translate directly.
- **PAT:** `GEN12_PAT_INDEX` 0..7 = WB, WC, WT, UC, WB, WB, WB, WB (`L/gt/intel_gtt.c:540-551`).
- **MOCS:** DG1 programs only `LNCFCMOCS` 0xb020.. (`L/gt/intel_mocs.c:318-339, 615-684`; `has_mocs()` is false
  on DGFX). The `BLIT_CCTL` context register selects MOCS index 1 (UC) for blitter commands without a MOCS field
  (`L/gt/intel_workarounds.c:895-911`).
- **Engine init** (`L/gt/intel_execlists_submission.c:2804-2963`):
  1. `RING_CMD_CCTL` default MOCS.
  2. CSB pointer reset.
  3. `HWSTAM`.
  4. `RING_MODE` legacy-mode disable.
  5. `MI_MODE` `STOP_RING` clear.
  6. `RING_HWS_PGA`.
- **LRC:** 4 pages: PPHWSP, state, indirect-ctx, per-ctx BB.
  - State page layout from `gen12_xcs_offsets` (generated).
  - `CONTEXT_CONTROL` = inhibit-syn-ctx-switch + restore-inhibit on first use.
  - Ring registers, PML4 in PDP0.
  - Descriptor = LRCA | 0x119 (valid, privileged, legacy 64-bit), with the SW context id in bits 37+.
- **Submit:** ELSQ writes in the order port 1 lo/hi, port 0 lo/hi, then `EXECLIST_CONTROL` load.
- **Completion:**
  - The CSB in the HWSP is polled on each submit. A new ELSQ load waits until the previous one is promoted
    (`__gen12_csb_parse`). Stale `-1` entries are re-read from `EXECLISTS_STATUS_BUF{,2}` (`wa_csb_read`).
  - Each request starts with `MI_FLUSH_DW` + TLB invalidate (`gen12_emit_flush_xcs`). It ends with a stalling
    `MI_FLUSH_DW`, a post-sync seqno store to HWSP dword 0x40 through the GGTT, `MI_USER_INTERRUPT`,
    `MI_ARB_ON_OFF` and `MI_ARB_CHECK` (`gen12_emit_fini_breadcrumb_xcs`), with the tail 8-byte aligned.
  - `hw_wait_idle` polls the seqno. A lock-up logs HEAD/ACTHD/EIR/ESR/EXECLIST_STATUS and disables the
    blitter; the hooks then return false and gpu-srv uses the CPU.
- **Time limits** (`intel-common/hang.h`): an engine without any progress for 4 s is reset, and so is one whose request takes
  10 s, even with progress. `rest_hook` looks every 50 ms while work is unfinished, also when no program waits.
- **Ring:** 64 KiB. As in i915, a request stays below half the ring. Only moving to the other ring half waits, for the
  last request that used it. The wrap is padded with `MI_NOOP`.
- **PPGTT mirror:** `d.on_map`/`d.on_unmap` mirror every GGTT mapping. A change while the engine runs is
  followed by `GEN12_BLT_TLB_INV_CR` + the Wa_2207587034 OA TLB invalidation (`L/gt/intel_tlb.c`).
- **Commands** (gen12 `XY_*` commands are not in Mesa genxml (`M/genxml/gen60.xml:15-17`), so the layout
  follows i915 `intel_migrate.c` and the gen5 `XY_COLOR_BLT` layout in `M/genxml/gen50.xml:575-596`):
  - `XY_FAST_COPY_BLT` (0x42, 10 dwords, 32 bpp linear).
  - `XY_COLOR_BLT` (0x50, 7 dwords, 32 bpp, ROP 0xf0, RGBA write mask).
  - `XY_BLOCK_COPY_BLT` (0x41, 12 dwords) and `XY_FAST_COLOR_BLT` (0x44, 11 dwords) for 8 and 16 bpp. Both are in
    `M/genxml/gen120.xml`, and blorp emits them on Gfx12.0. MOCS index 1 for source and destination
    (`M/isl/isl.c`, DG1). Their own self-test clears `blt_narrow` on a mismatch; 32 bpp is not affected by that.
  - Mono expansion and text: no source gives a Gfx12 layout. i915 has only the pre-Gen8 `XY_MONO_SRC_COPY_IMM_BLT`,
    gvt lists `XY_TEXT_BLT` and `XY_TEXT_IMMEDIATE_BLT` by opcode for Gen8/9, and genxml stops at gen5. They are not
    used; text runs on the RCS.
- **Constraints:**
  - Surface bases must be 64-byte aligned: xe's migrate code rejects other `XY_FAST_COPY_BLT` addresses on
    parts without `MEM_COPY` (`XE/xe_migrate.c:2238-2241`).
  - Pitch must be a multiple of 4 and below 64 KiB; y + h must be at most 0x7fff.
  - Anything else returns false and uses the CPU path.
- **Overlapping copies:**
  - Copies within one surface whose rows overlap are split into bands of |dy - sy| rows. The bands are copied
    away from the overlap, with an `MI_FLUSH_DW` between them.
  - Same-row overlap goes to the CPU.
- **Hooks:**
  - `hw_fill_rect`, `hw_blit_2d`, `hw_wait_idle` (replaced by the 3D one when the RCS is up).
  - `blt_copy_linear` (used by `pipe_copy`): rows of 16 KiB, with a CPU fallback for unaligned or overlapping
    ranges.
  - `hw_fill_area`, `hw_copy_area`: 1, 2 and 4 byte pixels with independent pitches. gpu-srv passes packed 24 bpp
    copies as bytes with three times the width.
  - `blt_blit` (tried first by `pipe_blit`): 1:1 copies between linear surfaces of the same 1, 2 or 4 byte format.
  - `hw_blit_mono1bpp` (`render_rect.cc`, installed with the 3D hooks): one rectangle draw into an `R32_UINT` view of
    the target. The glyph rows are 32-bit words in a constant buffer of the batch, and the fragment shader selects
    the raw foreground or background word by the bit. Taller text is split into bands of 4092 words.
  - Fills and copies resolve and invalidate the render engine's shadows in the rows they touch.
  - Every BCS submission first waits for outstanding RCS work (`engine_order`), and the other way round, so
    the two engines never access a surface concurrently.
- **Bring-up:** the first request loads `BLIT_CCTL` by LRI. A fill+copy self-test in the pool tail is then
  checked by the CPU before the hooks are installed. If it fails, the display keeps working without the
  blitter.
- **GT workarounds:** the `dg1_gt_workarounds_init` entries are render, EU and media clock-gating settings.
  They are not applied in phase 2. `DFR_RATIO_EN_AND_CHICKEN` and `SUBSLICE_UNIT_LEVEL_CLKGATE2` are MCR
  registers and need `icl_wa_init_mcr` steering first, which is phase 3 work.

### RCS0 (`engine.cc`, `rcs.cc`)

- BCS0 and RCS0 share one execlists implementation (`engine.cc`): PPGTT, LRC image, ring, requests, CSB and
  breadcrumbs.
- **Context:** `gen12_rcs_offsets` LRC image (generated), 14 pages plus 2 WA BB pages, 256 KiB ring.
- **Bring-up order:**
  1. MCR steering to the lowest enabled DSS of slice 0 (`icl_wa_init_mcr`).
  2. DG1 GT and RCS engine workarounds by MMIO (`dg1_gt_workarounds_init`, `rcs_engine_wa_init`).
  3. Context workarounds as one LRI in the first request (`intel_engine_emit_ctx_wa`).
  4. L3 full-way allocation (`L3ALLOC` bit 9; DG1 has no validated L3 partitioning in Mesa).
  5. `PIPELINE_SELECT` 3D.
  6. A `PIPE_CONTROL` post-sync write self-test.
- **Requests:** the gen12 RCS invalidate and fini breadcrumbs (`gen12_emit_flush_rcs`,
  `gen12_emit_fini_breadcrumb_rcs`).
- **GT clock** (`gt_set_max_clock`): without a request the GT stays at its 200 MHz boot clock. The driver requests RP0
  from `RP_STATE_CAP` (0x145998) in `RPNSWREQ` (0xa008) and logs the clock of 0x1381b4.
- **Failure:** a failing RCS is logged and disabled. The display and blitter keep working, and every draw
  runs in software.

### Start, stop and crash of gpu-srv (`driver.cc`, `engine.cc`)

- **Start:** `engines_stop()` resets both engine domains before anything is set up, as an earlier driver may have left them running.
  Then `kDevMapPciDmaKeep` tells the kernel that this driver gives the GPU memory.
- **Orderly stop** (`hw_stop`, e.g. `load gpu-srv <path>` in `/proc/svc`): waits up to 1 s for the work of each engine, resets them
  and releases the hold.
- **Crash or kill:** the kernel holds the DMA memory until the next driver has reset the engines. The log says so:
  `pci 07:00.0 was not stopped, keeps 2048 KiB of driver #682`, later `stopped, frees 2048 KiB`.
- If the engines do not stop, the driver starts without the call, and memory that the kernel holds stays held.
- The display reads only LMEM and needs no part in this.

Tested on the DG1: several replacements in a row, and a kill followed by a new gpu-srv that passes `gltest`.

### EU instruction set and SWSB (`eu/gen.cc`, `eu/encode.cc`, `eu/flow.cc`, `eu/swsb.cc`)

- **Generation table (`gen.cc`):** `struct Gen` describes one hardware generation as data: field positions,
  opcode numbers and instruction forms, type codes, GRF size and count, branch units, scoreboard and flow
  model. Rows exist for Gfx4 to Gfx12.5 and Xe2; a newer generation lists only what differs from its parent.
- **Codec (`encode.cc`):** one description of each instruction form both encodes and decodes, so
  `decode(encode(i))` checks every field in both directions. It covers all opcodes of the generation, the
  B..UQ, HF, F, DF, V, UV and VF operand types, regions, align16, indirect addressing including `VxH`, flags and
  predication, accumulator and channel group controls, SIMD1 to SIMD32, 3-source align1 and align16, DPAS,
  BFN, SEND and SENDS with immediate or a0 descriptors, and SYNC.
- **Flow control (`flow.cc`):** `assemble()` resolves structured blocks, HALT, and label branches (JMPI, BRD,
  BRC, CALL, GOTO, JOIN) to the targets and units of the generation. CALLA takes an absolute address.
- **Scoreboard CFG:** HALT and label branches get edges to every place control can arrive, which is
  conservative.
- **Verified against Mesa** (host, `tmp/eu-isa/isa_test`): 4000 random instructions for every opcode of Gfx9,
  Gfx11, Gfx12, Gfx12.5 and Xe2 compared bit for bit with Mesa 27's `gen_encode`, plus the round trip
  (1240000 checks). Deliberate exceptions, all masked in the test and commented there:
  - CALL, CALLA and RET before Gfx12 follow the operand rules of Intel's IGA assembler, not Mesa, which
    never emits them;
  - the Gfx12.5 long pipe annotation uses 0x50 as in Mesa 21.3.9. Mesa 27 writes 0x20, which its own decoder
    does not read back.
- **Gfx4 to Gfx8** (`tmp/eu-isa/elk_test`): 4000 random instructions per opcode against elk's field setters, all
  8510 instructions of `elk/tests/gen*/*.expected`, and 7000 random structured programs against elk's branch
  patching (1499510 checks). elk has no encodings to compare for `JOIN`, nor for CALL, RET, BRD, BRC and GOTO
  beyond the target fields. The Gfx4 and Gfx5 mask stack opcodes (MSAVE, MREST, PUSH, POP) and Gfx6 FORK and
  CASE are not described: the references only give their numbers.
- **HALT** (`tmp/eu-isa/flow_test`): 6000 structured programs on Gfx9, Gfx11 and Gfx12 equal Mesa 21.3.9, whose
  rule that every channel must reach one final HALT applies to callers of `assemble()` too.
- **SWSB (`swsb.cc`):** `lower_scoreboard()` after Mesa's `brw_fs_scoreboard.cpp` and `brw_lower_scoreboard.cpp`:
  - RegDist for in-order dependencies: one pipe on Gfx12.0, float, integer and long pipes on Gfx12.5, and a math
    pipe on Xe2;
  - round-robin SBIDs for what is out of order: SEND, DPAS and, before Xe2, MATH;
  - propagation across the CFG and `SYNC.NOP` for what an annotation cannot express;
  - no second wait for a token within a block, except for NoMask instructions after a masked wait (Wa_1407528679).
  - The references do not say in which pipe Gfx12.5 and later count branches. Branches wait for all pipes and are not
    counted, which can only wait longer than needed.
- **Scoreboard test** (`tmp/eu-isa/swsb_test`): random programs with flow control on Gfx12, Gfx12.5 and Xe2, followed
  along random paths by a model that keeps every unfinished access until an annotation ends it (156000 checks).
  Gfx12.5 and Xe2 annotations have not run on hardware.
- Gen12 has no hardware interlock between in-order ALU instructions. Missing annotations give wrong results,
  not just slower code, so the hazard model below is part of the test set.
- **Cross-check method** (host, `tmp/eu-test`):
  - Mesa 21.3.9 `brw_eu_emit`, `brw_eu_validate` and the disassembler are built into
    `objs/mesa-brw/libbrwcheck.a` (`tmp/eu-test/mesa/build.sh`).
  - 40000 random instructions and 2000 random structured flow programs are emitted by both encoders and
    compared bit for bit, then validated and disassembled by Mesa.
  - Mesa's 23 scoreboard test cases.
  - An independent hazard model checks 3000 random programs.

### Messages (`eu/msg.cc`)

- One builder per shared function message returns the SFID and both descriptors, or the reason a generation has
  no such message: sampler (all message types, SIMD8/16, 16-bit payloads, header fields and the parameter
  order), HDC untyped, typed, byte, dword and OWORD block, A64, integer and float atomics, fences, render
  target read and write (dual source, replicated, per sample, coarse, slot groups), URB, pixel interpolator,
  gateway and barrier, thread end, and LSC load, store, atomic, 2D block and fence.
- SLM is the HDC with binding table index 254, scratch is index 253 (`Gen::scratch_bti`: 255 before Gfx7, a buffer at 240 on Gfx7.5) with the
  per-thread offset in the header.
- **Verified:** `msg_old_test` compares Gfx7.5 to Gfx12 with Mesa 21.3.9 (18834 checks), `msg_test` compares
  Gfx9 to Xe2 with Mesa 27 (536688 checks).
- Not built because the references leave them open: gather4 with per-pixel offsets on Xe2 (a packed parameter),
  float add atomics through the HDC, URB messages before Gfx7 and sampler messages before Gfx7.
- The descriptors are verified; only the SIMD8 messages of the shader compiler, without those for spilling, have run on hardware.

### Shader backend (`eu/isel.cc`, `eu/stage.cc`, `eu/ra.cc`, `eu/cg.cc`)

- Compiles `gpu::shader::Module` to Gfx12 code: SIMD8 VS, HS, DS and GS, SIMD8 and SIMD16 FS. `CgOptions::gen` selects Gfx7.5
  instead, see below. Hardware ABI details follow Mesa 21.3.9
  (`brw_fs*`, `brw_vec4*`, genxml).
- **Instruction selection:** all IR ALU, integer, conversion, derivative, texture and flow control ops.
  Integer division, float-to-int conversion and the min/max NaN cases follow the IR's definitions explicitly.
- **VS:** SoA attribute payload, SGVS VertexID/InstanceID, SIMD8 URB writes with EOT.
- **FS:** barycentrics, setup-data planes, FragCoord, FrontFace, kill through the f1.0 live mask, `SENDC`
  render-target writes.
- **SIMD16 FS:** built beside SIMD8 when it needs no spilling. Both kernels share push constants, setup data and
  bindings; the hardware picks one per thread. The SIMD16 kernel is KSP 2 in `3DSTATE_PS` with its own dispatch
  start register. Integer division and gradient samples run as two SIMD8 halves. `CgOptions::simd16` turns it off.
- **Samplers:** messages for every IR target. Gradients on cube maps become an explicit level of detail in the
  shader, as Mesa does on every generation; other gradients use `sample_d` and `sample_d_c`. `resinfo` counts
  whole cubes for cube arrays, as the surface's Depth field does.
  Cube directions are scaled so that their largest component is 1 (`cube_coord`, `nir_normalize_cubemap_coords` in
  Mesa on every generation); without it the DG1 picks a level of detail one too low where a quad reaches beyond the
  edge of its face. Explicit gradients belong to the unscaled direction, so `cube_lod` comes first.
- **Doubles:** see below.
- **Constants:** push constants, with an untyped-read pull path for overflow and relative addressing.
- **RET** inside flow control masks lanes off through BREAK and guard IFs.
- **Optimizer** (`opt.cc`): works on virtual registers between selection and allocation. Values that stay in one block
  get registers of their own; then copies and immediates are propagated (exchanging operands where only the second may
  be immediate), compares of a mask the flag already holds are dropped, a test against zero and its only SEL become
  CSEL, shift and mask pairs become BFE or BFI2, and dead code goes. Values sent or received by a message are computed
  and used in its registers. Constants of instructions without immediates share registers written once at the start.
  Over the programs of `cg_test` a third of the instructions disappear.
- **Scheduling** (`sched.cc`): list scheduling per block before allocation, by latency (the rough values of Mesa's
  scheduler) while fewer than three quarters of the registers are in use and by register pressure above that. Memory
  writes keep their order with every other memory access.
- **When registers run out** the program is compiled again without scheduling, then without in-place messages and with
  spilling. `CgOptions::optimize` turns all of this off.
- **Register allocation** (`ra.cc`): liveness per GRF on Mesa's CFG (including physical edges) and
  Chaitin-Briggs colouring over a dynamically sized interference graph, for registers of one or more GRFs.
  Thread payload registers are free after their last use. Message payloads and responses are registers of
  several GRFs; a payload that ends the thread goes to g112 and up. A write without an execution mask inside
  flow control conflicts with every value that waiting channels still hold. Messages of SIMD16 programs do the
  same, because their registers hold other channels than a value in the same place does.
- **Spilling** (`spill.cc`): when a register finds no place, colouring runs again with fixed message registers
  and six value registers set aside. The values with the lowest use count per conflict (loops weigh 8 times)
  live in scratch memory. Five of the registers cache spilled values within a basic block, the sixth is the
  message header. Transfers are OWORD block messages on the stateless surface. Writes store enabled channels
  only; a partial write reads the register first. Register pressure never rejects a shader; a thread payload that
  fills the register file drops push constants.
- **Test:** `tmp/xe-cg-test` runs compiled programs on a host EU simulator (`eusim.h`) and compares them
  with the IR interpreter (213176 checks), with Mesa's validator on every program and the hazard model on those
  without loops. Fragment programs run at both widths. All programs run again with 6, 8, 12 and 20 registers
  for values, and once without the optimizer. The simulated sampler takes cube coordinates as sent and checks their scale.
  `opt_test` runs random programs on virtual registers (flow control, predication, NoMask code, 8 channel halves,
  sampler and scratch messages) as they are and optimized, scheduled or spilled (29333 checks).
- **Not verified on hardware:** the OWORD block spill messages and SIMD16 dispatch,
  the optimizer and the scheduler, all of tessellation.

### Doubles

The EUs of the DG1 have no 64-bit float type. `eu::compile()` runs `lower_doubles()` with no native operation
(`integer_doubles()` in `eu/cg.cc`), once and ahead of the programs of both widths. All stages of OpenGL and Vulkan come
through there. The results are correctly rounded; denormals become 0.

Instructions of the SIMD8 program and the time to compile it on a Zen 5 host, for both doubles of a register side by side and
for one after the other in a loop (`in_turn`):

| Program | Side by side | In turn |
|---|---|---|
| `a + b` of dvec2 | 278, 0.5 ms | 193, 0.3 ms |
| `a * b` | 314, 0.5 ms | 210, 0.3 ms |
| `a / b` | 334, 0.6 ms | 224, 0.3 ms |
| `sqrt(a)`; `inversesqrt(a)` | 295, 0.5 ms; 540, 0.9 ms | 199, 0.3 ms; 328, 0.5 ms |
| `sqrt()`, `*` and `+` in a loop | 804, 1.4 ms | 527, 0.9 ms |
| dmat4 * dvec4 | 3516, 12 ms | 2090, 3.4 ms |
| dmat4 * dmat4 * dvec4 | 17196, 107 ms, no SIMD16 | 10088, 22 ms |
| `inverse(dmat4)` * dvec4 | 41583, 561 ms, no SIMD16 | 40160, 442 ms |

No SIMD8 program of these spills. The SIMD16 programs are as large, and those marked do not find registers. In turn, 13 percent
more instructions are executed for matrix products and 35 percent for random programs on the simulator. So programs take
the first form up to 4096 IR instructions, which are about two products of a dmat4 and a dvec4, and the second beyond.
`compact_temps()` is left out after the lowering: with it dmat4 * dmat4 finds no registers in SIMD16 and nothing gets smaller.
Most of the time goes to the scheduler and to the dependencies it collects, which grow faster than the program.

- **Products of 16 bits:** the hardware multiplies 32 by 16 bits, so `kIMul` takes three instructions. `Isel::note_words()`
  notes the components that a mask or a shift bounds to 16 bits within a basic block, and their products take one. This makes
  a multiplication of doubles 16 percent smaller, and dmat4 * dvec4 12 percent.
- **Start values:** by the PRM (volume 9, "math") INV and SQRT are within 1 ulp and RSQ within 3, far better than the 2^-14
  that `lower_doubles()` asks for. The integer code uses INV and SQRT only, to estimate the digits of a result.
- **`kPipeFeat2DoubleFma` is not reported:** `fma()` of GLSL is `kDMad` then, which may round twice and takes 252
  instead of 297 IR instructions.
- **OpenGL:** libGL reports 4.5 with the caps and formats of the driver, and 3.3 when only the doubles are taken away.

### Gfx7.5 programs (`CgOptions::gen = gen_for(75)`)

The same backend compiles for Haswell; `Gen` holds the differences. Facts follow Mesa's `elk` compiler and crocus.

- **Vertex and geometry threads** are SIMD4x2: channels 0-3 belong to the first vertex or primitive, 4-7 to the second.
  The code is SIMD8 align1 code in which the four channels of a vertex compute the same value. Payload vec4s are read
  with `<4;4,0>` regions, outputs leave as interleaved URB writes filled by NoMask moves of the first channel.
- **VS state:** GRF start 1 (push constants, then a GRF per vertex element), URB read length `urb_read_regs`, read offset
  0. Vertex and instance id are components 2 and 3 of one more element. The last write marks the URB entry complete.
- **GS state:** GRF start `grf_start`, read length `urb_read_regs`, read offset 0, no vertex handles, primitive id as
  `gs_prim_id` says. Dispatch is DUAL_OBJECT with `gs_dual`, SINGLE otherwise; the compiler picks SINGLE when two
  primitives need too many registers. Output vertex size is `(vue_slots + 1) / 2 * 2 - 1`, control data header size
  `gs_ctl_hwords`, control data format CUT, URB entry size `gs_entry_rows`. The entry holds the strip ends, then the
  vertices; the vertex counts travel in the header of the last message. Reorder mode is TRAILING in crocus.
- **HS threads** (`tess75.cc`) are SIMD4x2 in SINGLE_PATCH dispatch: each instance runs two invocations of one patch, the last one a
  single invocation when their number is odd, behind a test of the program. From the Haswell PRM (volume 7, hull shader stage):
  - The instances end in any order, and the last one has to release the input vertices. They count on a semaphore in the URB
    (`URB_ATOMIC_INC`, index from g0.2 in the message descriptor), and the last one sets it back to 0.
  - The patch header has places for the levels of the domain only, in an order of the domain, and the program writes zero to the
    rest. The program is therefore compiled for the domain (`CgOptions::domain`). Levels without a place that the shader
    writes have a slot of their own among the values of the patch, where the evaluation shader reads them.
  - Quads with equal spacing need inner levels of 2 where they are 1 and another level is above 1. The last instance corrects the
    header (`CgOptions::spacing`), and the levels as written stay in a slot of their own.
  - A barrier counts instances. The PRM states no order between URB writes and a gateway message. The program reads the URB back
    before the barrier, which is an inference from the order of messages to one shared function.
- **HS state:** GRF start `grf_start`, always 5: the PRM has the second register of vertex handles "when ICP Count > 7", so the
  program leaves the room for all 32. Vertex handles on, read length 0, `gs_invocations` instances, entry size `gs_entry_rows`.
- **DS threads** are SIMD4x2 with a vertex in each half. State: GRF start 2 and then push constants, read length `urb_read_regs`
  from the start of the patch, W coordinate for triangles. Up to 24 registers of the patch are pushed, the rest is read by messages.
- **FS state:** payload order as on Gfx12 (barycentrics, depth, W, push constants, setup data). Facing and layer come from
  g0. Interpolation is `PLN`. With more than one target or source 0 alpha the write carries g0 and g1 with target index,
  pixel mask and alpha flag. There is no null target bit: a program with `color_mask` 0 writes to binding table entry 0,
  which has to be a null surface.
- **Scratch:** byte scattered and OWORD block messages on surface 255 with base and size from g0.5 and g0.3. They need
  `PerThreadScratchSpace` and the base pointer in the stage's state. `Program::scratch` is in bytes and not rounded.
- **Samplers:** `ld` takes u, level, v, r; multisample fetches use `ld2dms` with zero for the MCS. Gathers use binding table
  entries from `kBtGather` on (`Program::gather_mask`).
- **Instructions** (`legalize.cc`): MAD, BFE and BFI2 only exist with align16 operands; derivatives are align16 ADDs.
  There is no CSEL, and BFI2 stays SIMD8 (WaForceSIMD8ForBFIInstruction). There is no SWSB and no split SEND, so spill
  writes copy their data behind the header.
- **Test:** `cg_test 75` (`tmp/xe-cg-test75`) runs the programs above on the simulator in SIMD4x2 (VS, GS with two or one
  primitives) and at both FS widths, with elk's validator, a decode and encode round trip, and the region rules of compressed
  instructions. 11288749 checks. `mut75.sh` there seeds faults in copies of the sources to show that they are found. Scratch
  memory is one area for each stage, with the thread numbers of a GT3 and what earlier threads left in it. Accesses to the part
  of another thread, outside of the area or before the thread wrote the place are errors.
- **On hardware:** the results are in [intel-gen6.md](intel-gen6.md).

### 3D pipe (`render*.cc`, phase 4)

- **State packers:** `gen/genxml.cc` reads Mesa's `gen120.xml` and emits freestanding, host-endian
  `pack()` functions (`xe_genxml.h`). Cross-checked against Mesa 21.3.9 `gen12_pack.h` with random field
  values (118 items).
- **Batches** (`render.cc`):
  - Each pipe draw is one batch with the full state, started from the ring by `MI_BATCH_BUFFER_START`
    through the PPGTT.
  - One ring request stays open for up to 32 batches (`request_batch`). A wait, the other engine, a full request
    or the end of the command stream (`hw_flush`) submits it (`request_flush`).
  - Each draw batch starts with a full flush, including the tile cache, and an invalidate.
- **Ordered uploads:** `pipe_write` and `pipe_write_rows` put their data into a batch, so it lands between the draws
  before and after it. Up to 16 KiB of dword aligned rows are `MI_STORE_DATA_IMM` commands after an end-of-pipe flush.
  Everything else is bulk data behind the commands of the batch, and a rectangle draw fetches it as an UINT texture
  (`rect_upload`).
- **Pixel reads** (`hw_read_rect`): a blitter copy into 1 MiB of system memory, because CPU reads of LMEM are
  uncached. Reads below 64 texels go through the CPU.
  - Batches are placed in a 16 MiB ring-allocated arena, at most 4 MiB each. A chunk is reused only after
    the request that last used it has completed.
  - Kernels live in a 4 MiB heap that is the instruction base.
- **State order** (`render_state.cc`, the iris order):
  1. `STATE_BASE_ADDRESS` with MOCS 10 (index 5, WB, L3) and 0xfffff buffer sizes.
  2. Cache invalidation, `DRAWING_RECTANGLE` and the 1x sample pattern.
  3. `PUSH_CONSTANT_ALLOC`, viewports with a guardband, and the URB.
  4. Blend and depth/stencil state, push constants, surfaces, binding tables and samplers.
  5. VS, HS, TE, DS, GS, stream output, CLIP, SF, RASTER, SBE, WM, PS, `PS_EXTRA` and `PS_BLEND`.
  6. Depth buffer, VF and `3DPRIMITIVE`.
  7. A final `PIPE_CONTROL` with `IndirectStatePointersDisable`.
- **URB:** 768 KiB, 8 L3 banks of which the compute engine keeps 4 KiB each, 32 KiB push constants. VS and DS entries have
  8 rows (32 VUE slots) or what a larger VUE needs; those of HS and GS are as large as the program says.
  `urb_split()` divides the URB between VS, HS, DS and GS as `intel_get_urb_config` does. Draws share a batch while their
  entries fit into those of the batch.
- **Push constants:**
  - Gen12 push constants are re-emitted in every batch.
  - Buffer 3 holds the absolute address (the anv/iris shift, which avoids `CS_DEBUG_MODE2`).
  - The driver vec4 is the base vertex for the VS and the Y flip for the FS.
  - UBO data is copied into the batch by `MI_COPY_MEM_MEM`, followed by a CS-stall and
    constant-invalidate `PIPE_CONTROL`.
- **Constant attributes:** a batch-local vertex buffer in slot 31 with pitch 0.
- **Workarounds:**
  - Wa_14010455700 / Wa_1806527549: D16 chicken bits, reloaded by LRI only when the depth format class
    changes.
  - Wa_1408224581: a `PIPE_CONTROL` after the depth buffer.
  - Wa_1409600907: a depth-stall flush before depth state changes.
  - The header-only SBE workaround.
- **Native layout** (`render_native.cc`, `HwCaps::native_layout`). Typed textures and all depth buffers exist once, in the
  hardware's layout: there is no linear original and no copy. Sampling, drawing, clears, blits and storage images use
  any level and layer in place, by its number in the surface state.
  - Y tiles with all levels and layers (`GFX4_2D`), also for 3D textures. Stencil follows depth as an R8 surface with the
    same levels and layers. 1D colour textures are linear (`GFX9_1D`), 1D depth is laid out as 2D.
  - Alignment in elements: colour 4x4, depth 8x4, D16 8x8, stencil 16x8. 32-bit colour needs HALIGN 8 in Y tiles
    (GEN_BUG_1406667188), and the slices of a 3D texture start at whole tile rows (Surface QPitch).
  - Uploads travel in the batch: small ones as stores into the 16-byte columns of the tiles, larger ones as the source of a
    copy draw. Reads are draws into system memory. Copies with buffers (`pipe_tex_copy`) are one draw per layer and aspect.
  - Levels of compressed formats are copied as parts of one large uint surface that starts at their tile, as the hardware
    aligns the levels of uint formats to other sizes.
  - Copies within one image go through linear memory, as the parts may overlap.
  - Storage images are typed 2D surfaces with texel coordinates, 1D ones buffers of texels. The bounds are still compared in
    the shader.
  - Linear remain: formats with 3, 6 or 12 bytes, sizes above the limits, and everything after `set tile_tex 0`.
- **Window buffers** (`tiles.cc`, see "Colour buffers in the driver's layout" in gpu-3d-interface.md) are in Y tiles, too, so
  drawing, sampling, 2D fills and copies use them in place.
  - The plane shows Y tiles with `PLANE_CTL` tiling 4, a stride in tiles and its own watermarks, which count whole groups of
    four lines. A flip to another layout waits for `PLANE_SURFLIVE`, so that stride and address change together.
  - The CPU has no linear view of tiles in LMEM. Its rows are blitter copies in system memory.
  - Copies that overlap go in bands of rows, or through system memory within the same rows.
  - `tile_rt` is on. `tile_scanout` is off until `tiletest` ran on a DG1 with a monitor.
- **Hierarchical depth** (`render_hiz.cc`; on Gfx12 `render_depth.cc`). Single-sampled native depth has a buffer with 16 bytes
  for 8 x 4 pixels behind its planes, which costs an eighth of 32-bit depth. Depth tests reject whole blocks with it, and a
  clear of a whole level writes only this buffer, together with the stencil.
  - Each level and layer has a state (`HizState`), as only depth tests know both buffers. Sampling, copies, blits and reads
    resolve the levels and layers that they touch first (`hiz_access`). After a write by anything else the next depth test
    sets the hierarchical buffer up again.
  - There is one clear value for an image. Before it changes, all other levels and layers that may use it are resolved.
  - After a reset of the engine all states count as invalid. The stencil has no such buffer and needs no resolve.
  - The operations are `3DSTATE_WM_HZ_OP` on one level and layer. `set hiz 0` in `/dev/fb0/ctl` turns all of it off; buffers in
    use are resolved at their next use.
  - Not done: multisampled depth, depth compression (CCS), sampling without a resolve. Not yet run on a DG1.
  - Checked against the DG1 manual (volume 9, "Hierarchical Depth Buffer" and "Optimized Depth Buffer Clear"): order of the
    commands, clear value within the depth range of the viewport, whole 8x4 blocks, and a flush of the depth cache after
    clears and set-ups, which the start of the next batch does. Only software tiled rendering excludes it, antialiased lines
    do not, as they do on Sandy Bridge.
- **Antialiased lines** are drawn without antialiasing when a target has an integer format, on all generations (volume 2d,
  `3DSTATE_RASTER`).
- **Texel buffers:** the manual wants the address aligned to the size of a texel (volume 2d, `RENDER_SURFACE_STATE`), which an
  offset of 16 bytes is not for RGB32. Mesa relies on the sampler taking any address. To be tested on a DG1.
- **Order:** a batch ends before a draw that samples what the open draws wrote, for which a native texture counts with all its
  levels. Depth and stencil that draws only test do not end it.
- **Shadows** (`render_shadow.cc`) serve the surfaces that are still linear, with levels outer and layers inner
  (`pipe::linear_offset`): colour buffers of windows, and textures without a native layout. The GPU needs other layouts in
  two cases:
  - Depth and stencil buffers are always Y-tiled on Gen12 (not W-tiled as before), and stencil is a separate
    R8 buffer. Each has its own shadow, copied with UINT colour views (`R16_UINT`, `R32_UINT`,
    `R8G8B8A8_UINT` for Z24S8, `R8_UINT` for stencil). Resolving Z24S8 writes RGB for depth and alpha for
    stencil, so each shadow only touches its own bytes.
  - Mipmapped, array, cube and 3D textures need the `GFX4_2D` layout (HALIGN/VALIGN 4 elements; level 1
    below level 0, levels 2+ to the right of level 1, QPitch = slice height aligned to VALIGN). Every
    level and slice is written through a single-level linear render target at its computed offset.
  - Mipmapped 1D and 1D array textures use the linear `GFX9_1D` layout: levels side by side at 64 element
    alignment, one row per layer, QPitch in elements and no surface pitch.
  - Plain 2D textures with one level are sampled directly from the linear surface.
- **Shadow coherency:**
  - Shadows are matched by pool offset and parameters. They live in GPU-only LMEM, or with a full-size BAR in
    the quarter of LMEM the pool leaves to the driver. When that is full the least recently used ones go.
  - A draw that renders to a surface marks its shadows stale.
  - A dirty depth or stencil shadow is resolved before CPU access and other readers.
  - `hw_wait_idle` resolves all dirty shadows and then marks every shadow stale, because gpu-srv may
    write any surface by CPU afterwards.
- **All shadow conversions are RCS draws** (`render_rect.cc`, texel fetch or sample to an RT), not blitter
  copies. Gen12 `XY_FAST_COPY_BLT` Y-major support at 16 bpp, and fast copy on the RCS, are not established
  from i915, xe or Mesa.
- **Clears:** colour renders into linear memory. Depth is cleared in its shadow as a UINT colour, stencil with a
  stencil replace draw that honours any write mask. A full clear skips the shadow upload.
- **Blits:** same-format 1:1 copies use the blitter. Everything else is an RCS rect draw: texel fetch for
  integer formats, otherwise normalised sampling with clamp-to-edge.
- **Per-draw software fallback** (`pipe_draw_supported`, a new optional gpu-srv hook):
  - vertex formats without a Gen12 equivalent;
  - render target formats that cannot be rendered;
  - texture units 32 and above.

  Shaders the backend rejects (more than 32 VUE slots) fall back per shader.
- Shaders with equal IR share one object and its variants, across clients (`common/shader_cache.h`). Unused ones stay for
  the next program until they hold more than 8 MiB or the instruction memory is full.
- **Temp arrays:** up to 48 GRFs in total stay in registers, larger arrays live in scratch memory
  (`plan_scratch` in `eu/isel.cc`). Elements are dwords per lane, accessed with byte scattered messages on
  the stateless surface; g0.5 and g0.3 give the thread's base and size. `scratch_ready` grows one buffer per
  stage (thread bytes x hardware thread IDs) before the draw batch is built. Out-of-range reads return 0 and
  writes are dropped; elements never written are undefined.
- **Raster state:** logic op, line and polygon stipple, flat and two-sided colours (front and back colours
  take adjacent VUE slots, `INPUTATTR_FACING`) are 3D state, not shader variants. Smooth lines are quads, see "Smooth lines" in `intel-gen6.md`.
- **Edge flags** (`kPipeSetEdgeFlags`): vertex buffer 30 and a last vertex element with `EdgeFlagEnable`.
  The vertex fetcher consumes the flag, so shaders do not change.
- **Occlusion queries** (`render_query.cc`): `PIPE_CONTROL` stores `PS_DEPTH_COUNT`, after a depth stall of its own
  (required since gen10). A query also remembers the last request before its end, so that results become available in
  the order of the queries, with or without draws. The first counted draw of an interval stores the begin value and every counted draw the
  end value, in the draw's own batch, so begin and end need no submission. Only counted draws set
  `3DSTATE_WM` StatisticsEnable: clears, blits and shadow copies never count.
- **Dual source blending** (`Sem::kColor1`, Vulkan `dualSrcBlend`): the render target message carries both colours, which
  only SIMD8 messages can, so such programs have no SIMD16 kernel. Target 0 only. The `SRC1` factors are switched off for
  programs without a second colour, where the hardware does not allow them.
- **Timestamps** (`PipeQueryType::kTimestamp`): `PIPE_CONTROL` stores the time stamp counter after all commands before it,
  scaled to nanoseconds. libvk uses the query for `vkCmdWriteTimestamp` and reports `timestampValidBits` from
  `PipeCaps::timer_bits`, with 0 and no time where a pipe has no timer.
- **Sample shading** (`kPipeFeat2SampleShading`, Vulkan `sampleRateShading`; here Gfx12): a program runs once per
  sample when the shader reads `Sem::kSampleId` or `kSamplePos` or has `Io::sample` inputs (`shader::per_sample`), or when
  `min_shading` of `kPipeSetSamples` asks for more than one invocation per pixel, which then is one per sample. Programs that
  depend on the sample count are variants (`VarKey::samples`).
  - The hardware allows one dispatch width per sample: the SIMD16 kernel alone as KSP 0, or SIMD8 without one.
  - Payload: sample ids in g1.0 (four bits per subspan), then behind depth and W the sample positions
    (`POSOFFSET_SAMPLE`, a byte per coordinate in 1/16 pixel) and the coverage mask (`ICMS_NORMAL`). The mask is that of the
    pixel, per sample the shader keeps the bit of its own. FragCoord.xy is the pixel corner plus the sample position;
    FragCoord.z comes with the payload, with the interpolation mode left at its default as in Mesa.
  - Barycentrics at the sample instead of the pixel centre; centroid inputs stay.
  - `InterpC` uses the centroid barycentrics of the payload. `InterpS` and `InterpO` ask the pixel interpolator: a shared
    offset for a constant sample, offsets per pixel otherwise, in 1/16 pixel from the centre (-8 to 7). Sample positions come
    from a table in immediates, the same that `3DSTATE_SAMPLE_PATTERN` programs.
  - A written `Sem::kSampleMask` is a GRF of words between source 0 alpha and the colours of every render target write
    (`oMaskPresenttoRenderTarget`).
- **Viewport arrays** (`kPipeFeat2MultiViewport`, Vulkan `multiViewport`; Gfx12 only so far): `kPipeSetViewports` sets up to
  16 viewports and scissors, `DrawSetup::view`. SF_CLIP_VIEWPORT, CC_VIEWPORT (depth range) and SCISSOR_RECT are arrays of
  `views` elements; a view without scissor gets the whole range while another one has one.
  - `Sem::kViewport` is dword 2 of the VUE header, beside the layer in dword 1; vertex shaders may write both without a
    geometry shader (`kPipeFeat2VertexLayer`, `VK_EXT_shader_viewport_index_layer`). Fragment shaders read it from bits 30:27
    of g1.1.
  - `MaximumVPIndex` is the last view, the hardware takes index 0 for anything above it. It is 0 without a shader that writes
    the index.
- **Cull distances** (`kPipeFeat2CullDistance`, Vulkan `shaderCullDistance`, GL_ARB_cull_distance; Gfx12 only so far): the
  clipper tests the eight distances in VUE slots 2 and 3. Clip distance n stays component n, as the enable bits of the pipe
  select it there, and cull distances take the free components (`Program::clip_mask`, `cull_mask`). Readers (geometry and
  fragment shaders, stream output) need `Sem::kCullDist` vec4s in one piece: a vec4 that has a slot of its own is read from
  there, one that shares a slot is written a second time behind the distances. `UserClipDistanceCullTestEnableBitmask` is
  set in 3DSTATE_VS, 3DSTATE_DS or 3DSTATE_GS, whichever is last, and forced to the same value in 3DSTATE_CLIP.
- **Tessellation** (`kPipeFeat2Tessellation`, Vulkan `tessellationShader`; Gfx12 only so far), `eu/tess.cc` and
  `emit_tessellation()`:
  - Patches are `_3DPRIM_PATCHLIST_n`. gpu-srv makes a control shader for draws without one, so HS and DS are always both on.
  - **HS:** MULTI_PATCH dispatch, a thread per output vertex (Instance Count) for up to 8 patches, one a channel. Payload: g1
    URB handles of the patches, the primitive ids if read, a GRF of vertex handles per input vertex, push constants. Inputs
    are read from the URB through the handles. The program depends on the patch size and on the VUE of the vertex shader.
  - **URB entry of a patch** (`PatchLayout`), in slots of 16 bytes: two with the levels, the values of the patch, then those of
    each vertex, at most 32 KiB. The levels are in the reversed order of Gfx12 (`PatchHeaderLayout`): REVERSED for quads
    and isolines, REVERSED_TRI_INSIDE_SEPARATE for triangles. The two outer levels of isolines change places, so the
    program also depends on the domain.
  - **Barrier:** a data port fence, which Mesa uses for outputs before Gfx12.5, then a barrier message to the gateway with the
    barrier id of g0.2 and the number of threads.
  - **DS:** SIMD8_SINGLE_PATCH, a domain point per channel: u, v, w in g1 to g3, g4 URB handles, push constants from g5. Patch
    data is read through the handle in g0.0, the primitive id is g0.1. Outputs are a VUE as from a VS.
  - **3DSTATE_TE** names the winding with v down, so counter-clockwise of the IR is `OUTPUT_TRI_CW`.
  - The last of VS, DS and GS feeds stream output, the clipper and the fragment shader. `DerefBlockSize` is per polygon with
    a GS and with fewer than 324 DS entries.
  - Workarounds: 3DSTATE_HS precedes every `3DPRIMITIVE` (Wa_16011107343) because each draw has its full state; twice the
    number of instances stays below the threads (Wa_1604578095).
  - Limits: 32 vertices a patch, 32 vec4s per vertex and per patch, 1024 vec4s for a patch with all its vertices.
- **Vertex streams** (`PipeCaps::max_vertex_streams` of 4, GL_ARB_gpu_shader5):
  - The control data header of a GS with points and more than one stream has the format SID: two bits per vertex, up to 8 units of
    32 bytes. `Program::gs_streams` is the number of streams.
  - `3DSTATE_SO_DECL_LIST` has declarations and buffer selects per stream. Its length is that of the longest one.
  - Streams without declarations get a hole in a disabled buffer. Without entries the hardware does no overflow
    detection for them, with one it counts in `SO_PRIM_STORAGE_NEEDED` and writes nothing (DG1 manual, volume 2d,
    `3DSTATE_SO_BUFFER_INDEX`: SO Buffer Enable). When all four buffers are in use they have no entries, and their count of
    generated primitives is not certain.
  - The stream output stage stays on for these programs, also without buffers: off, it ignores `RenderStreamSelect` and
    would rasterize all streams.
  - Queries: `CL_INVOCATION_COUNT` and `SO_PRIM_STORAGE_NEEDED1..3` for generated primitives, `SO_NUM_PRIMS_WRITTEN0..3`.
  - Not yet run on hardware.
- **Pipeline statistics** (`kPipeFeat2PipelineStats`): the counters and their use are those of Haswell (docs/intel-gen6.md), read after
  one stall for all open queries. `PS_INVOCATION_COUNT` counts pixels with helper pixels and needs no factor (DG1 PRM Vol 2c; Mesa divides
  by 4 on Haswell and Gen8 only). Direct dispatches are added up by the CPU, indirect ones read `TS_GPGPU_THREADS_DISPATCHED`.
  - `StatisticsEnable` of all stages follows `DrawSetup::statistics`. Before, rectangles of the driver between two draws of a query
    (clears, blits) counted in `GL_PRIMITIVES_GENERATED`.
  - Not yet run on hardware.
- **Votes** (`kPipeFeat2GroupVote`, GL_ARB_shader_group_vote): a group is a thread. f0.0 is cleared, a compare writes the bits
  of its running channels, and the flag register moves to a register that all channels read. Discarded pixels are masked out.
  Not yet run on hardware.
- **Helper invocations** (`kPipeFeat2HelperInput`, `Sem::kHelper`): g1.7 has the mask of the lit pixels, or samples of a program
  that runs per sample, while the dispatch mask has whole subspans (PRM volume 9, pixel shader payload). The program starts
  with a move of the mask to f0.0 that selects between true and false. Not yet run on hardware.
- **Stencil views** (`kFmtCapTexture` of `kS8Uint`, GL_ARB_stencil_texturing, GL_ARB_texture_stencil8; Gfx12 and Gfx6): the stencil byte is read
  as a channel of the packed linear texels, alpha of `R8G8B8A8_UINT` for Z24S8 and green of `R32G32_UINT` for Z32F S8X24
  (whose X24 bits are 0). The channel select moves it to red, and the border colour is the same in all channels.
  Multisampled textures have the stencil as an interleaved `R8_UINT` surface of its own, the one that draws use.
- **Draws without a target:** drawing rectangle, guardband and null surface have the maximum size and all layers, so that
  only the viewport and the scissor limit the draw. The samples of `kPipeSetTargets` (`kPipeFeat2EmptySamples`,
  GL_ARB_framebuffer_no_attachments) go to 3DSTATE_MULTISAMPLE, the sample mask and the program variant
  as those of a target do; the null surface has no sample count.
- **BC6H and BC7** (`kPipeFeat2TexBptc`; with BC1 to BC5 Vulkan `textureCompressionBC`): surface formats 417 to 420, 16 byte
  blocks laid out like BC3. Haswell has the formats too, its driver does not announce them yet. The software pipe decodes
  them with `gpu/core/util/bptc.h`.
- **ETC2 and EAC** (`kPipeFeat2TexEtc2`, GL_ARB_ES3_compatibility): surface formats 426 to 431 and 448 to 451 of Gfx8 and
  later, with the block layout of BC1 and BC3. Vulkan `textureCompressionETC2` is not announced yet.
- **Storage buffers and images of graphics stages** (`PipeCaps::max_gfx_storage_bufs`, `max_gfx_images`; `HwCaps::gfx_stores`,
  Gfx12 only so far, for writes and images): programs of all graphics stages, also hull and domain programs, use the messages and surfaces of compute
  programs (below), with the sizes of images in push constants. Buffers are RAW surfaces at `kBtBuf` + binding. The hardware
  checks the bounds; unbound ones are null surfaces and read 0. Draws, transfers and dispatches that write what the open draws
  read or write, or read what they write, start a new batch; every batch begins with a data cache flush and the invalidation.
- **Stores of fragment shaders:** the programs run with the vector mask, so their messages that write are predicated on the
  pixels in f1.0. The channels of the other stages are all real. It starts with the dispatch mask in g1.7 and loses discarded pixels. Images combine it with the check of the
  coordinates in f0.0. 3DSTATE_WM forces the dispatch and puts the tests behind the program (EDSC_PSEXEC), or before it for
  `Module::early_depth` (EDSC_PREPS, which must not force the dispatch); 3DSTATE_PS_EXTRA has the UAV bit (iris_state.c,
  genX_gfx_state.c). Tests and stores come in the right order on the DG1. Occlusion queries do not see discarded pixels also with
  tests before the program: the hardware counts behind it (piglit `arb_shader_image_load_store-early-z`, "occlusion query
  test/early-z pass", a known failure of Mesa on these generations too).
- **Range of a storage buffer** in every stage: `RENDER_SURFACE_STATE` holds 32 bits of bytes for RAW buffers (Width 7, Height
  14, Depth 11 bits), so `max_storage_range` is 4 GiB - 4, the last dword a 32-bit byte address reaches. Haswell announces
  neither of the two.
- **PipeCaps:**
  - Level `kSm4`.
  - Features: hardware vertex processing, flow control, VS textures, integers, NPOT, 3D/cube/array
    textures, float textures and render targets, compressed textures, instancing, independent blend,
    depth clamp, shadow samplers.
  - Limits: 16384 for 2D and cube textures, 2048 for 3D and layers, 32 texture units per stage (samplers 16 to 31 through a message header),
    all of them in `max_tex_bindings`, too, 8 render targets, 16 varyings, 4096 constant vec4s.
  - No instruction or temp limits: values beyond the register file live in scratch memory.
  - Point size up to 255.875, line width up to 7.9921875.

### Compute (`eu/compute.cc`, `render_compute.cc`)

Gfx12.0 still runs compute shaders on the media pipeline (`GPGPU_WALKER`, not the `COMPUTE_WALKER` of 12.5). Sources: Mesa
`anv/genX_cmd_compute.c`, `iris_upload_gpgpu_walker`, `brw_compile_cs.cpp`.

- **A dispatch is one batch:** end-of-pipe sync, `STATE_BASE_ADDRESS` while the 3D pipeline is selected (Wa_1607854226),
  read cache invalidation, HDC flush, `PIPELINE_SELECT` GPGPU, CS stall, `MEDIA_VFE_STATE`, `MEDIA_CURBE_LOAD`,
  `MEDIA_INTERFACE_DESCRIPTOR_LOAD`, `GPGPU_WALKER`, `MEDIA_STATE_FLUSH`, HDC + DC + tile cache flush with a post-sync write,
  invalidation, `PIPELINE_SELECT` 3D. Draws therefore always start from the 3D pipeline.
- **SIMD width:** 16 channels for more than 8 invocations when that needs no spilling, else 8; more than 512 invocations
  always take 16. 64 threads at most, so 1024 invocations.
- **Payload:** g0 (workgroup id in dwords 1, 6 and 7, barrier id in 2), push constants as cross-thread constants, then one GRF of
  16-bit local ids per thread and dimension that is used. The driver writes the ids, x fastest.
- **Storage buffers:** RAW surfaces, bounds checked by the hardware. Unbound ones are null surfaces. Ranges as for graphics stages.
- **Images:** the linear texels of the level as typed buffer surfaces of up to 2^27 texels each. The shader checks the
  coordinates against (width, height, layers, row length) in a driver constant. Formats without typed messages (BGRA8, 565,
  4444, 5551, 10:10:10:2, sRGB, R11G11B10) are packed and unpacked by the shader from R16_UINT or R32_UINT, so programs with
  images are variants by bound format. R9G9B9E5 is refused. R32_FLOAT images are R32_UINT surfaces, which typed atomics need
  (PRM volume 9); the bits are the same for reads and writes.
- **Shared memory:** BTI 254, 64 KB at most. The shader checks addresses, because the hardware rounds the size up.
- **Barriers:** data cache fences (buffers, shared memory), then the gateway message and `SYNC.BAR`. A workgroup that fits
  one thread only needs the fence.
- **Indirect dispatch:** the command streamer loads `GPGPU_DISPATCHDIM*` from the buffer. `MI_MATH` and `MI_PREDICATE` skip
  the walker when a count exceeds 65535, and gl_NumWorkGroups is copied into the push constants.
- **Time limit:** four seconds without progress count as a lock-up (`intel-common/hang.h`, `kHangUs` in `gt.h`).
  - Progress is a fence, ACTHD or a pipeline counter that moves, so any number of draws may follow each other.
  - A single primitive or dispatch must end within the limit. Measured on the DG1: the counters (0x2318-0x2350, per slice
    0x22c8-0x22f8) and SC/SAMPLER_INSTDONE stand still until a draw is complete; ROW_INSTDONE moves back and forth.
  - The kernel ends a server call after 5 s, so the limit stays below it.

## Generic layers

- The 2D commands (`kComposite`, `kText`, all pixel formats) are described in [gpu-2d.md](gpu-2d.md).
- Bring-up needed no generic changes in gpu-srv, GL, VK or the kernel. The driver plugs into `FbDev`, using the
  `pci-bars` work (`kDevMap` op 3, BAR mapping, WC).
- `gpu/drivers/common/mode.{h,cc}` and `dmt_data.h` (with `gen/dmtgen.cc`) are the vendor-neutral mode code
  shared with the NVIDIA display core (`gpu/drivers/nv-common/disp.cc`).
- **Phase 4 generic change** (`gpu/drivers/fb_drv.h`, `gpu/gpu-srv/pipe_srv.cc`):
  - A new optional `pipe_draw_supported` hook. When it returns false, gpu-srv runs that one draw with the
    software programs, under the same conditions as the existing per-shader fallback.
  - gpu-srv now creates the software program of a driver-compiled shader the first time a draw needs it.
  - This also fixes a mixed state (hardware VS with a software FS) that left `st.fs` null.
- `gen/genxml.cc` added `MI_COPY_MEM_MEM` to its whitelist.

## Host test

`tmp/xe-test` (not committed, like the nv-display test) builds the driver sources against a mock `mmio.h` and
a DG1 simulator, with `-fsanitize=undefined,bounds`:

```
tmp/xe-test/build.sh && tmp/xe-test/xe_test
```

The simulator models:

- forcewake acks, including a stuck ack that needs the fallback kick;
- the pcode mailbox (init status, CDCLK prepare and voltage, WM latency, SAGV block time);
- `LMEM_INIT`, GSMBASE/DSMBASE, GGTT PTEs, and BAR2 as host memory;
- power wells, fuses, the DE PLL, DPLLs, DBUF, `TRANSCONF` state, combo PHY group writes and `PIPE_FRMCOUNT`;
- GMBUS and DP AUX sinks:
  - EDID over DDC and I2C-over-AUX;
  - DPCD;
  - link training that requires a swing adjustment and checks `DP_TP_CTL`, `DDI_BUF_CTL`, the DDI clock and the
    DPLL frequency against the link rate;
- BCS0:
  - ELSQ/`EXECLIST_CONTROL`;
  - context restore by parsing the LRC's LRI list;
  - lite restore of a running context;
  - CSB entries in the HWSP (or stale, served from `EXECLISTS_STATUS_BUF`);
  - `MI_FLUSH_DW` post-sync;
  - `XY_COLOR_BLT`, `XY_FAST_COPY_BLT`, `XY_FAST_COLOR_BLT` and `XY_BLOCK_COPY_BLT` executed through the context's
    PPGTT, flagging misencoded fields, unaligned bases and overlapping copies.

Coverage:

- **Algorithms:**
  - the WRPLL sweep 25-340 MHz against a direct port of `icl_calc_wrpll`;
  - the DP combo PLL table;
  - M/N against `intel_link_compute_m_n`;
  - CDCLK_CTL `0x00380158` at 172.8 MHz.
- **Uncore and memory:** forcewake (including the fallback kick), pcode, the LMEM layout and GGTT
  map/unmap.
- **Probe scenarios:**
  - HDMI 1080p on port B, with the enable order, timings, levels, DDB, flip, cursor and a mode change;
  - DP 1440p on port D;
  - DP with EQ failing at HBR, retrained at HBR2 x2 with TPS3;
  - DVI on port A;
  - failure exits: no sink, `LMEM_INIT` clear, pcode never ready, no DEPRESENT, and the blitter not working
    while the display still comes up.
- **Blitter:**
  - engine init and PAT/LNCFCMOCS values;
  - the LRC image against `gen12_xcs_offsets`;
  - the descriptor;
  - the exact dwords of all four commands;
  - 4000 random 8, 16 and 32 bpp fills and copies between surfaces of different pitches;
  - 6000 random fills/copies (including overlapping scrolls) across ring wraps and lite restores, compared
    with a CPU reference;
  - the pipe hooks;
  - the PPGTT mirror with TLB invalidation;
  - stale CSB entries;
  - an engine hang timeout.

- **3D:** `MI_BATCH_BUFFER_START` on the RCS is recorded and not executed. The batches are decoded with
  Mesa 21.3.9 `intel_batch_decoder` (`tmp/xe-dec/build-lib.sh` builds `objs/mesa-dec/libmesadec.a`; set
  `XE_DEC_DUMP=1` to print them). The checks cover:
  - no unknown instruction;
  - one full state set per `3DPRIMITIVE`;
  - topology, index format, base vertex and instance count;
  - the depth buffer format, pitch and write enable;
  - the decoded `RENDER_SURFACE_STATE` of every binding table entry: formats, array, mip count and QPitch;
  - the `GFX4_2D` offset of every level and slice upload;
  - the stencil-preserving channel masks of the Z24S8 resolve and clear;
  - when shadows are refreshed or resolved, and the stencil fallback.

- **Compute** (`tmp/xe-test/compute.inc`): the commands of a dispatch are interpreted, including the register, predicate and
  copy commands, and its workgroups run on the EU simulator with only the state the packets point to. Memory has to match
  the software pipeline. `tmp/xe-cg-test/cs_test.cc` does the same with generated programs: ids, masks, atomics, barriers,
  every image format and target, spilling, random access orders.

- **Tessellation:** `tmp/xe-cg-test/tess.inc` runs HS and DS programs, also those from SPIR-V, on the EU simulator and
  compares URB entries with the interpreter; barriers stop the threads of a patch. `tmp/xe-test/tess3d.inc` checks the packets
  of all domains, spacings, windings and patch sizes, the URB partition, constants, textures and samplers of both stages, a GS
  and stream output behind the DS. The tessellator itself is not modelled: `gpu/core/util/test/run_tess.sh` compares the
  software one with Mesa's.

- **1 bpp text:** target, vertices and glyph words are read back from the submitted batch, the fragment shader runs in
  the IR interpreter, and every pixel is compared with the glyph bits.

Result: 3566 checks passed, 0 failed. Mutation check: a wrong `XY_COLOR_BLT` depth and the previous DP rate
list (with eDP intermediate rates) each make it fail.

## Generated tables

`gen/xegen.cc` is a host tool with a small C preprocessor and initializer parser. It reads the Linux sources
and writes `xe_tables.h`, which records its source file:line and the Intel MIT notice:

- forcewake ranges;
- shadowed registers;
- DG1 MOCS;
- combo PHY buffer translations;
- CDCLK table;
- DP combo PLL tables;
- procmon;
- `gen12_xcs_offsets`.

Rebuild it with:

```
clang++ -std=c++20 -O1 -o tmp/xegen gpu/drivers/intel-xe/gen/xegen.cc
tmp/xegen /home/ai/src/linux gpu/drivers/intel-xe/xe_tables.h
```

## Open questions

1. **Board / BIOS:** exact device ID, BAR2 size (ReBAR / Above-4G), and whether the host BIOS lets the card
   firmware complete LMEM training (`LMEM_INIT`).
2. **Output:** which monitor and connector to test with (HDMI or DP, and which port). The driver probes all four.
3. **DMC:** whether loading `dg1_dmc_ver2_02.bin` is allowed. It is only needed for DC states (power saving).
   The driver keeps DC states off.
4. **GGTT size:** `GMCH_CTRL.GGMS` is in PCI config space, which gpu-srv cannot read. The driver uses the
   8 MiB GSM half of BAR0 (4 GiB GGTT), as i915's `gen6_gttadr_offset` does.
5. **QGV/SAGV:** with more than one QGV point, i915 masks SAGV off through pcode 0xe after computing per-point
   bandwidth from MCHBAR timings (`D/intel_bw.c:76-109, 1008-1022`). The driver programs the SAGV level-0
   watermark instead. Underruns at high modes would point here.
6. **Fast copy layout:** the gen12 `XY_FAST_COPY_BLT` color-depth and pitch field widths are not in genxml.
   The driver uses the i915 `intel_migrate.c` encoding (32 bpp, byte pitch). `XY_COLOR_BLT` uses the gen5
   genxml layout, with the 64-bit address as in i915's gen8+ `XY_COLOR_BLT` users. The 8 and 16 bpp commands follow
   genxml gen120, but have not run on the card yet.
7. **3D facts not established from i915, xe, Mesa or genxml** (marked unverified in the code; the first one also
   concerns the push constants of dispatches, which `MEDIA_CURBE_LOAD` reads). These need
   hardware tests:
   - whether `MI_COPY_MEM_MEM` writes are visible to the following constant fetch after the CS-stall /
     constant-invalidate `PIPE_CONTROL`;
   - the base alignment rules for linear render targets at arbitrary mip and slice offsets;
   - DG1 pixel-pipe hashing setup;
   - binding table pool state in a fresh context;
   - Wa_16011448509;
   - the gen12 A0 buffer workaround on DG1;
   - seamless cube filtering (`CUBE` + `OVERRIDE` as i965) compared with the software path;
   - the `SAMPLER_STATE` shadow function inversion and the result channels of shadow compares;
   - `gl_PrimitiveID` in a fragment shader behind a DS without GS: the SBE override is programmed as in Mesa, which does not
     say that the id is that of the patch;
   - the shader-side items listed in BUGS.md (MATH POW edge cases, PointCoord orientation, the FragCoord
     +0.5 offset, SEL with NaN).
8. **Engine workarounds:** whether the gen12 indirect-context timestamp WA and the AUX-table invalidation
   (`FLUSH_DW_CCS`, `GEN12_BCS0_AUX_INV`) are needed when CCS is never used.


## Precision of single precision functions

The version of OpenGL depends on section 4.7.1 of GLSL 4.60. The PRM (volume 9, "math") promises less than it for two functions,
but the card keeps every limit. Largest errors of `glsuite --precision 64` on a DG1, 2026-12-17:

| Function | GLSL | PRM | Measured |
|---|---|---|---|
| `inversesqrt()` | 2 ulp | 3 ulp | 0.97 ulp |
| `log2()` outside of [0.5, 2] | 3 ulp | relative 2^-21, 4 to 8 ulp | 0.79 ulp |
| `x / y`; `1.0 / x` | 2.5 ulp | 1 ulp for `1.0 / x` | 2.39 ulp; 0.99 ulp |
| `exp2()` | 3 + 2 * abs(x) ulp | 3 ulp | 1.69 ulp, where 5 are allowed |

These are samples and no proof. Should another card exceed a limit: a Newton step for `inversesqrt()` takes 5 instructions more,
10 with a test that keeps the results for 0 and infinity, and `log2()` from the exponent and a polynomial of the mantissa 32 more.
The exponent plus LOG of the mantissa does not suffice, as its absolute error of 2^-21 is 4 ulp for results between 1 and 2.

## Battlemage (Xe2_HPG)

Working status 2026-12-21 (QEMU with the real B70 PF passed through; real-hardware display not yet):

- **PCI IDs:** `8086:E212` (Arc Pro B50) and `8086:E223` (Arc Pro B70), GMD_ID `0x05008000` (graphics 20.02 Xe2_HPG).
  The native driver is probed by default. If the UEFI GOP framebuffer is on this GPU but cannot be adopted (see
  Display), the probe declines so gpu-srv keeps its `boot-fb`; `intel_xe_bmg=1` forces headless takeover.
- **PF/VF:** `VF_CAP` (`0x1901f8` bit 0) detects a VF. VFs skip pcode, `LMEM_INIT` and forcewake register access.
  Engine bring-up is exercised on the PF only; the VF needs the GuC-relay path and is untested.
- **Forcewake:** GT ack moved to `0xDFC`, first GT has only GT+Render domains (`kFwGt`, `kFwRender`).
- **GGTT:** heap starts at 4 MiB (WOPCM); LMEM GGTT PTEs select PAT index 2 (`WB`) with bit 53. Flushes also
  use the GuC TLB invalidation descriptor (`0xCF80` bit 6, `0xCF7C` bit 0) when GuC is not running.
- **PPGTT (5-level!):** Linux's `bmg_desc` has `vm_max_level = 4` even with `va_bits = 48`, so the hardware walk
  starts at an extra top level: L4 root indexed by VA bits 56:48, then L3 47:39, L2 38:30, L1 29:21 (2 MiB huge
  leaf) and L0 20:12. Forgetting the root level makes every PPGTT access hang the engine. Leaf PTEs carry
  `LM`/DM bit 11 and PAT index 3 (bits 3 and 4); non-leaf entries carry PAT0/1 too. The root pointer in
  `CTX_PDP0` (0x274/0x270) is a PDE: `present | RW | PAT3`.
- **PAT / MOCS:** PAT has 32 MCR entries (`0x4800..0x481C`, `0x4848..0x48A4`; 16..19 reserved zero), plus
  `PAT_PTA` at `0x4820`, `PAT_ATS` at `0x47FC`. MCR writes take `STEER_SEMAPHORE` (`0xFD0`) and set
  `MTL_MCR_SELECTOR` (`0xFD4` bit 31) for multicast. `GLOBAL_MOCS` (`0x4000..0x403C`) has 16 entries (UC index 3,
  unused entries index 4). `CMD_CCTL` and `BLIT_CCTL` default MOCS index 3.
- **LRC:** Xe2 layouts in `xe_tables.h` (`kXe2{Rcs,Bcs,Xcs}Offsets`), RCS 4 pages, BCS 2 pages. Exec list descriptors
  have no class/instance on Xe2; the 16-bit SW context ID is at bit 39 (first context is 2). The ring starts with
  `MI_ARB_ON_OFF | MI_ARB_ENABLE` (also re-seeded after an engine reset). `CTX_ASID` stays 0 for normal VMs.
- **BCS0 blitter:** Xe2 has 16-dword `XY_FAST_COLOR_BLT` (depth bits 19:21, MOCS bits 27:24, pitch-1) and
  `MEM_COPY` (`0x5A`, matrix copy, independent byte pitches, MOCS bits 31:28 / 6:3) instead of
  `XY_FAST_COPY_BLT`; linear fills and copies use these. Tiling is Tile4 (no Y-tile): fills use the 16-dword
  `XY_FAST_COLOR_BLT` with tiling 2 and pitch in dwords, and tiled/mixed copies use the Xe2 22-dword
  `XY_BLOCK_COPY_BLT` with 2D surface state fields (width/height, qpitch, HALIGN/VALIGN). Linear copies still use
  `MEM_COPY`. The BCS0 self-test covers linear and Tile4 fills/copies for 8..128 bpp. BCS0 self-tests pass.
- **RCS0:** self-test and batch execution pass, and reset works. The DG1 3D pipeline state does not complete a
  primitive on Xe2 (the end-of-batch `PIPE_CONTROL` stalls waiting for the draw), so `render_init`/`rect_init`
  are skipped on BMG and `gpu-srv` reports `3d sw` and uses its software 3D backend (`glgears --verify` passes).
  Native Xe2 3D state is the next big piece.
- **Display:** The DG1 `Xe2_LPD` display core differences are not implemented yet. When the UEFI GOP
  framebuffer is inside BAR2 (`PciDevInfo.fb_boot_off`, `fb_boot_bar == 2`), the driver looks up the GGTT
  run the firmware plane scans out, reserves that GGTT range and the matching VRAM pool, and draws into the
  firmware framebuffer (`gop-fb` in the info line); otherwise it runs headless at 1920x1080. The GOP mode is
  fixed. No DP/HDMI modeset, page flip or hardware cursor on BMG yet.
- **Memory:** BAR2 is mapped write-combining; `wmb()` plus a register write (`VF_CAP`) flushes WC writes before
  submitting. The pool is capped at 256 MiB (208 MiB usable) because GGTT mapping programs one PTE per 4 KiB page.

## Hardware status

First run on 2026-12-15: DG1 `8086:4905` in an AMD Zen 2 machine whose firmware assigned neither BAR.

Piglit on 2026-12-17: 5304 of 5642 tests pass and 161 do not apply, of 2820 more commands of its OpenGL profile 2386 pass and 420 do
not apply. Run of 2026-12-17 (72abe417): `glsuite` 183/183, `vksuite` 4570/4570, `2dsuite` 2203/2203, `vklost` in all modes. New on the card
were native tiling, HiZ, GPU resets, tessellation, storage buffers and images, Vulkan compute and doubles. `glbench`, clear, 16
layers and swap at 1920x1080: 2.25 ms, 3.30 ms with `set hiz 0` and `set tile_tex 0`.

- **Working:** pcode, LMEM (4024 MiB), GGTT, HDMI output at 1920x1080, BCS0 and RCS0 self-tests, GL and Vulkan
  through the 3D pipeline without software draws (`gltest` 30/30, `glsuite` 83/83, `2dsuite` 2195/2195, `vksuite` 22/22).
- **Not checked yet:** DisplayPort, page flip tearing, hardware cursor, long runs.
- **Found on hardware:**
  - CMP converts its result mask from the source type. A D destination with F sources always reads 0, so the
    destination takes the source type.
  - DBUF slices can need longer than 10 us to report their power state; the driver polls for up to 200 us.
  - The 32x16 bit integer multiply halves need a scalar region when the operand is a uniform.
  - Colour and depth / stencil views of one Y-tiled surface share the tile layout (depth copies and clears).
  - Cube directions with a largest component other than 1 select a level of detail that is too low where a pixel
    quad reaches beyond the edge of a face.
  - `PS_DEPTH_COUNT` does not advance for draws without `3DSTATE_WM` StatisticsEnable.
  - Sampling a 1D surface in Y tiles, as depth always is, needs its pitch. The field is ignored for linear 1D surfaces only.
  - A shader that writes a sample mask switches alpha to coverage off. The compiler combines both (`Isel::alpha_mask()`).

## Hardware bring-up checklist

1. **Preconditions:**
   - `lspci -vv`: BAR0 16 MiB, BAR2 size (ReBAR state).
   - Boot log line `probe: DG1 device ... BAR2 bytes ...`.
2. **pcode and LMEM:**
   - No `MMIO or pcode uncore init not ready` message.
   - No `LMEM_INIT clear` message. If it appears, record the FWSTS values and the BIOS settings.
3. **LMEM layout:** the `lmem: size`, `DSM` and `CPU-visible bytes` lines must be plausible (DG1 = 4 GiB).
4. **GGTT:** `ggtt: size 0x100000000`.
5. **Display core:**
   - `display: core up, ref kHz 0x9600 (38400) cdclk kHz ...`.
   - No `PG0 fuse`, `PW1` or `cdclk: pcode` failures.
6. **Latency:** `display: WM latency us L0 ..` is non-zero and plausible (a few µs).
7. **Detection:** a `DP sink` or `TMDS sink` line for the connected port.
8. **Mode and output:**
   - `display: mode W x H`.
   - The monitor shows the gpu-srv framebuffer.
   - `/dev/fb0/ctl` reports `intel-xe ... ok`.
9. **DP only:** `dp: link trained, rate kHz ..., lanes ...`. Otherwise record which phase (CR or EQ) failed.
10. **Flips and cursor:** page flips with vsync do not tear. The hardware cursor moves, including negative
    positions at the top-left edge.
11. **Blitter:**
    - `blt: BCS0 up, self-test ok, seqno 0x3` and `blt` in the `/dev/fb0/ctl` info.
    - On failure: the `blt: ...` reason, plus the HEAD/ACTHD/EIR/ESR/EXECLIST_STATUS dump.
    - No `blt: 8/16 bpp self-test mismatch` line. After a timeout there the whole blitter is off.
    - `hw_fill_rect` / `hw_blit_2d` output matches the software path.
12. **Stability:** check for FIFO underruns (`DE_PIPE_IIR` bit 31) after a few minutes at the native mode.
13. **RCS:**
    - `rcs: RCS0 up, self-test ok, seqno ...` and `rcs 3d` in the `/dev/fb0/ctl` info.
    - Otherwise record the `rcs failed:` / `3d failed:` reason and any `render:` log lines (a
      `render: shader runs in software` line names the backend's reason).
14. **3D:** compare the GL demos and `gl_glsl` scenes with the software renderer:
    - first clears, blits and untextured triangles;
    - then textures (2D, mipmapped, array, cube, 3D);
    - then the depth formats Z16, Z24S8 and Z32F.

    On a GPU hang, record the HEAD/ACTHD/EIR/ESR dump of the RCS. There is no on-target batch dump yet.
15. **2D:** run `2dsuite` (see [gpu-2d.md](gpu-2d.md)):
    - `composition on the GPU` in the first line and `SUMMARY: ... 0 failed` in the last;
    - few `commands on the CPU`: only `kBlitMono1bpp` into `kA8` has no hardware path here;
    - then `2dsuite --bench`, and a full-screen scroll in `term`.
