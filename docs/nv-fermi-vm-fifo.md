# NVIDIA GF100 (chipset 0xC0, GTX 480) bring-up spec: MMU / BAR / PRAMIN / PFIFO / pushbuffer

Scope: everything except the PGRAPH golden context (covered separately in `nv-fermi-gr.md`).
Target model: the card was POSTed by the VBIOS; the firmware VESA/GOP framebuffer is active;
all GPU memory lives in VRAM; gpu-srv has BAR0 (MMIO) and a 32 MiB window of BAR1 mapped.

Citation roots:
- `N/` = `/home/ai/src/ps3/rsx/linux-7.2/drivers/gpu/drm/nouveau/`
- `M/` = `/home/ai/src/ps3/rsx/mesa/` (read only; Mesa's AGENTS.md forbids AI edits)

Tags: **UNVERIFIED** = nouveau does not establish it (inference or open question); test it on the hardware.
Field names in quotes are nouveau comments or NVIDIA class headers. Where nouveau writes a magic value
without explaining it, the value is given and the meaning is marked UNVERIFIED.

---------------------------------------------------------------------------------------------------

## 0. Which nouveau implementations chipset 0xC0 uses

`N/nvkm/engine/device/base.c:1288-1320` (`nvc0_chipset`, name "GF100"), selected at `base.c:3309`:

| subdev/engine | implementation | notes |
|---|---|---|
| bar | `gf100_bar_new` | `N/nvkm/subdev/bar/gf100.c` |
| fb / ram | `gf100_fb_new` / `gf100_ram_new` | `N/nvkm/subdev/fb/gf100.c`, `ramgf100.c` (not `gf108_ram`) |
| imem | `nv50_instmem_new` | PRAMIN window + BAR3 ("bar2" in nouveau) |
| ltc | `gf100_ltc_new` | |
| mc | `gf100_mc_new` | |
| mmu | `gf100_mmu_new` | `vmmgf100.c` |
| pci | `gf100_pci_new` | (GF106/GF108/GF116/GF117/GF119 use `gf106_pci`) |
| privring | `gf100_privring_new` | (GF117/GF119 use `gf117_privring`) |
| timer | `nv41_timer_new` | |
| ce | `gf100_ce_new`, mask 0x3 | two copy engines CE0, CE1 |
| disp | **`gt215_disp_new`** | NV50-style EVO display, NOT gf119 |
| fifo | `gf100_fifo_new` | class FERMI_CHANNEL_GPFIFO = 0x906F |
| gr | `gf100_gr_new` | |

There is no `top` subdev on GF100 (topology tables start with Kepler), so engine reset bits come from the
static MC table (`nvkm_mc_reset_mask`, `N/nvkm/subdev/mc/base.c:51-69`: `nvkm_top_reset()` returns 0 → MC table).

---------------------------------------------------------------------------------------------------

## 1. Identification, PMC, PRIV ring, PTIMER

### 1.1 PMC_BOOT_1 endianness (0x000004)
`N/nvkm/engine/device/base.c:3120-3138`: read 0x000004; 0x00000000 = little-endian GPU,
0x01000001 = big-endian. nouveau writes 0x01000001 only to toggle the mode when CPU and GPU endianness
differ (`base.c:3130-3134`). On x86_64 just verify the value is 0.

### 1.2 PMC_BOOT_0 (0x000000)
`N/nvkm/engine/device/base.c:3190, 3214-3216`:
- valid "new style" id if `(boot0 & 0x1f000000) != 0`
- chipset = `(boot0 & 0x1ff00000) >> 20` → must be **0x0C0**
- chiprev = `boot0 & 0x000000ff`
- `(chipset & 0x1f0) == 0x0c0 || 0x0d0` → card_type NV_C0 (Fermi) (`base.c:3232-3233`)

### 1.3 POST state check
`N/nvkm/subdev/devinit/gf100.c:97-101`: `0x02240c` bit 1 is set by devinit; `post needed = !(rd32(0x2240c) & 2)`.
Use it as a sanity check that the VBIOS POSTed the card.

Engine-fuse disables, `gf100_devinit_disable`, `devinit/gf100.c:67-88`: `0x022500` bit0 DISP fused off,
bit1 MSPDEC+MSPPP, bit2 MSVLD, bit3 MSENC, bit8 CE0, bit9 CE1.

### 1.4 Crystal (only if you reprogram PTIMER)
`N/nvkm/engine/device/base.c:3383-3398`: strap = `rd32(0x101000) & 0x00400040`:
0x00000000 → 13.5 MHz, 0x00000040 → 14.318 MHz, 0x00400000 → 27 MHz, 0x00400040 → 25 MHz.

### 1.5 PMC_ENABLE (0x000200) and reset
- MC init: `wr32(0x000200, 0xffffffff)` "everything on" (`N/nvkm/subdev/mc/nv50.c:41-45`, used by gf100_mc `mc/gf100.c:69`).
- Disable: `mask(0x200, bits, 0)`; enable: `mask(0x200, bits, bits)` then **read back 0x200** (posting read)
  (`N/nvkm/subdev/mc/nv04.c:34-46`).
- Reset = disable then enable (`N/nvkm/subdev/mc/base.c:72-79`).
- GF100 reset bit table (`N/nvkm/subdev/mc/gf100.c:26-37`):

| bit | unit |
|---|---|
| 0x00000002 | MSPPP |
| 0x00000040 | CE0 |
| 0x00000080 | CE1 |
| 0x00000100 | **PFIFO** |
| 0x00001000 | **PGRAPH** |
| 0x00002000 | PMU (noauto: not reset on fini) |
| 0x00008000 | MSVLD |
| 0x00020000 | MSPDEC |

- Sequence nouveau uses: `nvkm_device_init()` runs preinit, then `nvkm_device_fini(POWEROFF)` which
  calls `nvkm_mc_reset()` for every subdev (`N/nvkm/core/subdev.c:85`, `engine/device/base.c:3044-3048`),
  then inits in layout order (`N/include/nvkm/core/layout.h`: pci, bios, devinit, privring, ..., mc, bus, timer,
  instmem, fb, ltc, mmu, bar, ..., ce, disp, dma, fifo, gr). PFIFO is reset again in its own preinit
  (`N/nvkm/engine/fifo/base.c:328-331`: `nvkm_mc_reset(FIFO)` → pulse bit 8).
  PGRAPH: `N/nvkm/engine/gr/gf100.c:2334-2338` disable/enable (GR agent).
- **Do not toggle any 0x200 bit that is not in the table above** — the display is not in the GF100 reset
  table, and nouveau never resets it via 0x200; keep it untouched so the firmware scanout keeps running.
  Writing 0xffffffff only enables, it never clears.
- `0x000204` is the PBDMA enable mask (see §6.1), not a PMC_ENABLE extension.

### 1.6 PMC interrupts (for completeness)
`N/nvkm/subdev/mc/gf100.c:39-59`, `gt215.c:57-70`, `nv04.c:72-105`, `N/nvkm/core/intr.c:164-226`:
- 0x000100 = stall INTR pending (leaf 0), 0x000104 = non-stall pending (leaf 1, `intr_nonstall=true` → 2 leaves, `mc/base.c:141`).
- 0x000140 / 0x000144 = master enable per leaf: write 0 to unarm, 1 to rearm.
- 0x000640 / 0x000644 = per-bit mask (gt215 style): `mask(0x640, m, m)` allow, `mask(0x640, m, 0)` block.
- Stall bits: 0x00000100 PFIFO, 0x00001000 PGRAPH, 0x00000020 CE0, 0x00000040 CE1, 0x04000000 DISP,
  0x40000000 PRIVRING, 0x10000000 BUS, 0x08002000 FB, 0x02000000 LTC, 0x01000000 PMU, 0x00200000 GPIO/I2C,
  0x00100000 PTIMER, 0x00040000 THERM, 0x00020000 MSPDEC, 0x00008000 MSVLD, 0x00000001 MSPPP.
- IRQ handler order: write 0x140/0x144 = 0; if MSI, rearm MSI by `wr08(BAR0 + 0x088000 + 0x704, 0xff)`
  (`N/nvkm/subdev/pci/gf100.c:26-30`, PCI config mirror at BAR0+0x088000 `pci/gf100.c:81`); read 0x100/0x104;
  dispatch; sanity check `rd32(0) != 0xffffffff`; write 0x140/0x144 = 1.
- Polling-only operation is fine: leave 0x140/0x144 = 0 and poll 0x100 + unit status registers.

### 1.7 PRIV ring (GF100)
The VBIOS starts/enumerates the ring; nouveau GF100 has **no ring-start sequence** (unlike gk20a
`privring/gk20a.c:33-37`), only timeout setup — `gf100_privring_init`, `N/nvkm/subdev/privring/gf100.c:99-109`:
```
mask(0x122310, 0x0003ffff, 0x00000800)
wr32(0x12232c, 0x00100064)
wr32(0x122330, 0x00100064)
wr32(0x122334, 0x00100064)
mask(0x122348, 0x0003ffff, 0x00000100)
```
PRIVRING interrupt (`privring/gf100.c:57-97`): status 0x121c58 (HUB bits 15:8, ROP bits 31:16), 0x121c5c (GPC bits);
unit counts 0x121c70/74/78; fault addr/data/stat at 0x122120/4/8 + i*0x400 (HUB), 0x124120.. (ROP), 0x128120.. (GPC).
Ack: `mask(0x121c4c, 0x3f, 0x02)` then wait `(rd32(0x121c4c) & 0x3f) == 0` (2 s).

BUS (MMIO) faults, useful while debugging (`N/nvkm/subdev/bus/gf100.c:30-65`): init `wr32(0x1100, 0xffffffff)`,
`wr32(0x1140, 0x0000000e)`; on `0x1100 & 0xe`: addr `0x9084` (bit1 = write, addr & 0xfffffc), data `0x9088`,
cause bits 0x2 "!ENGINE", 0x4 "PRIVRING", 0x8 "TIMEOUT"; ack: `wr32(0x9084, 0)`, `wr32(0x1100, stat & 0xe)`.

### 1.8 PTIMER (timeouts)
`N/nvkm/subdev/timer/nv04.c:43-54`, regs `timer/regsnv04.h`:
```
do { hi = rd32(0x9410); lo = rd32(0x9400); } while (hi != rd32(0x9410));
t_ns = (u64)hi << 32 | lo;
```
After nouveau's `nv41_timer_init` (`timer/nv41.c:27-69`: 0x9220 = m-1, 0x9200 numerator, 0x9210 denominator,
aiming for 31.25 MHz input → nanosecond timestamps) the value is in ns. On a POSTed card the timer already runs;
**UNVERIFIED** whether the VBIOS programs ns resolution — either reprogram exactly like nv41_timer_init using
the crystal from §1.4, or calibrate against the CPU TSC. All nouveau waits are 2000 ms (`nvkm_msec(device, 2000, ...)`)
except channel/runlist waits (`fifo->timeout.chan_msec = 10000`, `N/nvkm/engine/fifo/base.c:390`).

---------------------------------------------------------------------------------------------------

## 2. VRAM size, FB, LTC

### 2.1 VRAM size — `gf100_ram_ctor`, `N/nvkm/subdev/fb/ramgf100.c:466-564`
```
fbps   = rd32(0x022438)              // number of FBPs (ramgf100.c:500)
fbpao  = rd32(0x022554)              // FBP disable mask, bit i = FBP i disabled (ramgf100.c:486)
for fbp in 0..fbps-1:
    if !(fbpao & (1<<fbp)):
        size_mib = rd32(0x11020c + fbp*0x1000)   // MiB, ramgf100.c:466-469 (GF100: FBPA index == FBP index)
        ltcs = 1
        lcomm = min(lcomm, (size_mib/ltcs) << 20); total += size_mib << 20; ltcn += ltcs
lower = lcomm * ltcn
if lower != total: "mixed memory": lower part at [0, lower), the rest at
        ubase = lcomm + 0x2_0000_0000 (gf100_ram.upper, ramgf100.c:657-658)
```
GTX 480: expect 6 FBPs × 256 MiB, uniform → total 1536 MiB, linear [0, total). Still implement the
mixed check generically (fail or ignore the upper part).

Reserved by nouveau, never allocate (`ramgf100.c:497-498, 553-560`):
- `[0, 256 KiB)` "vga memory"
- `[total - 1 MiB, total)` "vbios etc"

(GF108-class parts use `gf108_ram_probe_fbp_amount` with multiple FBPAs per FBP, `0x02243c`
total FBPA count — not used on GF100. `N/nvkm/subdev/fb/ramgf108.c:27-41`.)

Memory training (`gf100_ram_init`, `ramgf100.c:423-463`) only loads GDDR5 training patterns for later
reclocking; with the VBIOS clocks you do not need it.

### 2.2 FB init — `N/nvkm/subdev/fb/base.c:190-222`, `fb/gf100.c`
1. `0x100c10 = sysmem_flush_page_addr >> 8` (`fb/gf100.c:80-87`, also in preinit `fb/base.c:224-229`).
   nouveau allocates a 4 KiB **host** page (`fb/base.c:280-289`, GFP_DMA32). See §9 item 1 — this is the
   one place nouveau puts state in system memory.
2. clock gating (therm, optional; skip).
3. Big page size: `fb->page = 17` by default on GF100 (`fb/gf100.c:132`, `fb/base.c:278`), programmed in
   `gf100_fb_init_page` (`fb/gf100.c:68-77`):
   - 128 KiB big pages: `mask(0x100c80, 0x00000001, 0x00000000)`
   - 64 KiB big pages:  `mask(0x100c80, 0x00000001, 0x00000001)`
   Program this **before** building any page tables; it selects the PDE/LPT geometry (§3.2).
4. FB interrupt: PMC bits 0x08000000 "PFFB", 0x00002000 "PBFB" (`fb/gf100.c:30-41`), debug only.
5. `fb->mmu_rd` / `fb->mmu_wr`: two VRAM buffers of `1 << page` bytes (128 KiB) (`fb/gf100.c:44-65`) whose
   addresses GR writes to `0x4188b4` (wr) / `0x4188b8` (rd) (`N/nvkm/engine/gr/gf100.c:2276-2277`) — "MMU debug"
   buffers; allocate them in VRAM for the GR agent.

### 2.3 LTC (L2) — `N/nvkm/subdev/ltc/gf100.c`, `ltc/base.c:95-111`
One-time (`gf100_ltc_oneinit`, `ltc/gf100.c:207-223`):
```
parts = rd32(0x022438); mask = rd32(0x022554)
ltc_nr = popcount of enabled FBPs (bit clear in mask)
lts_nr = rd32(0x17e8dc) >> 28          // slices per LTC
```
Tag (compression) RAM (`gf100_ltc_oneinit_tag_ram`, `ltc/gf100.c:153-205`):
```
bits       = (rd32(0x100c80) & 0x00001000) ? 16 : 17      // comptag bits in PTE (meaning of bit 12: UNVERIFIED)
num_tags   = min((vram_size >> 17) / 4, 1 << bits), rounded up to 64
tag_align  = ltc_nr * 0x800
tag_margin = max(tag_align, 0x6000)
tag_size   = (num_tags/64)*0x6000 + tag_margin + tag_align
alloc tag_size bytes VRAM (4 KiB aligned)
tag_base   = ceil((addr + tag_margin) / tag_align)
```
Init (`gf100_ltc_init`, `ltc/gf100.c:225-235`), after ZBC table clears (`ltc/base.c:100-107`, GR agent):
```
lpg128 = !(rd32(0x100c80) & 1)
mask(0x17e820, 0x00100000, 0)          // "INTR_EN &= ~0x10"
wr32(0x17e8d8, ltc_nr)
wr32(0x17e8d4, tag_base)
mask(0x17e8c0, 0x00000002, lpg128 ? 2 : 0)
```
If you never use compressed kinds you can skip the tag RAM allocation; nouveau's no-VRAM path leaves
`tag_base = 0` / `num_tags = 0` (`ltc/gf100.c:163-167`) — **UNVERIFIED** whether `0x17e8d4 = 0` is safe with VRAM
present; cheapest safe choice is to allocate the tag RAM as nouveau does (≈ 0x6000·(N/64) bytes, tiny).
`0x17e8c0` bit 1 **must** match the big-page size chosen in §2.2.

LTC maintenance (used by nouveau on gk20a only; on GF100 BAR accesses go through L2 so no explicit LTC
flush is needed for VRAM-only operation):
- flush: `wr32(0x70010, 1)`, wait `(rd32(0x70010) & 3) == 0` (`ltc/gf100.c:138-149`)
- invalidate: `wr32(0x70004, 1)`, wait `(rd32(0x70004) & 3) == 0` (`ltc/gf100.c:125-136`)
- comptag clear: `0x17e8cc = start`, `0x17e8d0 = limit`, `0x17e8c8 = 4`; wait each `0x1410c8 + c*0x2000 + s*0x400 == 0` (`ltc/gf100.c:30-53`)

LTC interrupt: PMC bit 0x02000000; `mask = rd32(0x00017c)` (bit per LTC); per slice
`intr = rd32(0x141020 + c*0x2000 + s*0x400)`, write back to ack (`ltc/gf100.c:92-123`).

---------------------------------------------------------------------------------------------------

## 3. GF100 MMU

### 3.1 Geometry (`N/nvkm/subdev/mmu/vmmgf100.c:152-178`, `vmm.h:97-108`, VA bits computed `vmm.c:1131-1142`)
VA width = **40 bits** (1 TiB) in both modes. Entries are 64-bit (8 bytes). All PD/PT memory 4 KiB aligned.

| big page (0x100c80 bit0) | level | VA bits indexed | entries | table size |
|---|---|---|---|---|
| 128 KiB (bit0=0, nouveau default) | PD | 39:27 (13 bits) | 8192 | 64 KiB |
| | LPT (128 KiB pages) | 26:17 (10 bits) | 1024 | 8 KiB |
| | SPT (4 KiB pages) | 26:12 (15 bits) | 32768 | 256 KiB |
| 64 KiB (bit0=1) | PD | 39:26 (14 bits) | 16384 | 128 KiB |
| | LPT (64 KiB pages) | 25:16 (10 bits) | 1024 | 8 KiB |
| | SPT (4 KiB pages) | 25:12 (14 bits) | 16384 | 128 KiB |

Each PDE covers 128 MiB (128 KiB mode) or 64 MiB (64 KiB mode) and carries **two** pointers: one LPT and one SPT.
The PD is always allocated full size by nouveau (`vmm.c:1155-1160`), also for the small BAR VMs.

### 3.2 PDE layout — `gf100_vmm_pgd_pde`, `vmmgf100.c:105-144`
In nouveau `pt[0]` = LPT, `pt[1]` = SPT (`vmm.c:142, 262`: index = `type == SPT`).
```
bits  1:0   LPT aperture: 0 = not present, 1 = VRAM, 2 = SYSMEM coherent, 3 = SYSMEM non-coherent
bits  3:2   written 0 by nouveau (meaning UNVERIFIED, possibly LPT size)
bits 31:4   LPT address >> 12   (encoded as  pt_addr >> 8, address 4 KiB aligned)
bits 33:32  SPT aperture: 0 = not present, 1 = VRAM, 2 = SYS coherent, 3 = SYS non-coherent
bit  34     SPT VOL (set only for SYS)
bit  35     LPT VOL (set only for SYS)
bits 63:36  SPT address >> 12   (encoded as  pt_addr << 24)
```
VRAM-only: `pde = (lpt ? (1 | lpt_addr >> 8) : 0) | (spt ? ((1ull << 32) | spt_addr << 24) : 0)`.
**Gotcha:** PDE VRAM aperture is **1**, but PTE VRAM aperture is **0** (validity is a separate bit in PTEs).

### 3.3 PTE layout (same for 4 KiB and big pages) — `vmmgf100.c:31-55, 314-319, 323-333`
```
bit  0      VALID
bit  1      PRIV
bit  2      READ_ONLY
bits 31:4   physical address >> 12  (encoded as  addr >> 8; big pages: addr must be page aligned)
bit  32     VOL (nouveau: set for SYSMEM targets only)
bits 34:33  aperture: 0 = VRAM, 2 = SYSMEM coherent, 3 = SYSMEM non-coherent
bits 43:36  KIND (storage type, 8 bits)
bits 60:44  comptag line (17 bits) — only for compressed kinds with tag RAM
```
Plain VRAM PTE: `pte = (addr >> 8) | ((u64)kind << 36) | 1`.
Unmapped = 0 (`gf100_vmm_pgt_unmap`, `vmmgf100.c:90-95`). GF100 has no "sparse" PTE encoding (no `.sparse` in `gf100_vmm_pgt`).
Do not populate both the LPTE and the SPTEs for the same VA; nouveau never does (`vmm.c:281-300`) — use one
granularity per 128 MiB PDE region.

### 3.4 Kinds — `N/nvkm/subdev/mmu/gf100.c:32-74`, Mesa `M/src/gallium/drivers/nouveau/nvc0/nvc0_miptree.c:88-198`
`gf100_mmu_kind[k]`: 0xff = invalid kind, `kind[k] != k` = compressed kind whose uncompressed fallback is `kind[k]`
(nouveau falls back if no tags are available, `vmmgf100.c:282-312`). All kinds below are self-mapped (uncompressed):

| use | kind | source |
|---|---|---|
| pitch-linear (scanout, 2D pitch, linear buffers, pushbuf, GPFIFO, fences, page tables, contexts) | **0x00** | nvc0_miptree.c:192-195 |
| Z16 blocklinear | 0x01 | nvc0_miptree.c:99-104 |
| Z24S8 ("S8_UINT_Z24_UNORM", X8Z24) | **0x46** | :105-112 |
| Z24X8 / Z24_UNORM_S8_UINT | 0x11 | :113-120 |
| Z32F | 0x7b | :121-126 |
| Z32F_S8 | 0xc3 | :127-133 |
| blocklinear color (any bpp, generic 16Bx2) | **0xfe** | :134-155 |
| display pitch scanout (NV507D SET_PARAMS KIND_PITCH) | 0x00 | `N/include/nvhw/class/cl507d.h` (SET_PARAMS_KIND_KIND_PITCH) |

Mesa always pairs blocklinear layout with a non-zero kind and kind 0 with pitch layout
(`nvc0_miptree.c:513-524`). **UNVERIFIED** whether blocklinear rendering/Z works through kind-0 PTEs; assume it does not.
Design consequence for a single linear VA: map VRAM several times as kind aliases, e.g.
`VA = 0x00_0000_0000 + off` kind 0x00, `VA = 0x10_0000_0000 + off` kind 0xfe, `VA = 0x20_0000_0000 + off` kind 0x46 (Z24S8),
… (big pages, 128 MiB per LPT). The same physical byte has a different layout per kind, so a given surface
must always be accessed through the same alias (CPU via BAR1 identity = kind 0 only sees pitch surfaces meaningfully).

### 3.5 Instance block VM fields — `gf100_vmm_join_`, `vmmgf100.c:341-363`; `gf100_vmm_part` `:335-339`
Used by every instance block (BAR1, BAR3, channels):
```
inst+0x200 (u32)  PD address[31:12] << 12 | bit2 VOL (SYS only) | bits1:0 PD aperture (0 = VRAM, 2 = SYS, 3 = SYS ncoh)
inst+0x204 (u32)  PD address[39:32]
inst+0x208 (u32)  (vm_limit - 1) low 32 bits
inst+0x20c (u32)  (vm_limit - 1) high bits
```
(nouveau writes 0x200 and 0x208 as 64-bit words.) Detach = zero 0x200..0x20f.
`vm_limit`: channel VMs `1 << 40` (nouveau user VMM `nvif_vmm_ctor(..., PAGE_SIZE, 0, ...)` → start 4 KiB, limit 2^40,
`N/nouveau_vmm.c:134-135`, `vmm.c:1203-1208`), BAR VMs `bar_len` (`bar/gf100.c:102-103`).

### 3.6 TLB invalidate — `gf100_vmm_invalidate`, `vmmgf100.c:180-234`
Before invalidating, the PTE/PDE writes made through BAR1/BAR3/PRAMIN must have reached memory:
nouveau does `wmb(); BAR flush` on every `nvkm_done()` of an instobj (`N/nvkm/subdev/instmem/nv50.c:191-199`,
PT writes are bracketed by kmap/done in `VMM_MAP_ITER`, `mmu/vmm.h:327,346`).
```
// 0. BAR flush (g84_bar_flush, bar/g84.c:28-40)
wr32(0x070000, 0x00000001); wait until !(rd32(0x070000) & 0x00000002)      (2 s)
// 1. wait for a free flush slot
wait until (rd32(0x100c80) & 0x00ff0000) != 0                               (2 s)
// 2. select PDB (skip if type has ALL_PDB)
wr32(0x100cb8, ((pd_addr >> 12) << 4) | aperture)     // aperture 0 = VRAM, 2 = SYS, 3 = SYS ncoh
// 3. trigger
wr32(0x100cbc, 0x80000000 | type)
//    type bit0 = PAGE_ALL, bit1 = ALL_PDB, bit2 = HUB_ONLY
// 4. wait for completion ("flush queued?")
wait until (rd32(0x100c80) & 0x00008000) != 0                               (2 s)
```
`gf100_vmm_flush` (`:227-234`): type = 0x1 (PAGE_ALL), plus 0x4 (HUB_ONLY) when the VM is a BAR VM.
If one PD is shared between BAR1 and channels (see §4.4), use type 0x1 without HUB_ONLY.
Serialise invalidates (nouveau holds `mmu->mutex`).

From inside a channel the host class can also invalidate: `MEM_OP_A/B` with `MMU_TLB_INVALIDATE` (§7.4).

---------------------------------------------------------------------------------------------------

## 4. BAR1 / BAR3

### 4.1 PCI BAR numbering (`N/nvkm/engine/device/pci.c:1564-1581`)
BAR0 = MMIO (32-bit). nouveau "BAR1_FB" = next resource (PCI BAR1, 64-bit → occupies BAR1+BAR2).
nouveau "BAR2_INST" = next resource after that (PCI **BAR3**, 64-bit). So nouveau's "bar2" code is GF100 PCI BAR3.
Read the BAR sizes from PCI config space (GTX 480 BAR1 is typically 128 MiB, BAR3 64 MiB — **UNVERIFIED** for your board).

### 4.2 BAR1 setup — `N/nvkm/subdev/bar/gf100.c:37-58, 83-146`
1. Allocate a 4 KiB instance block in VRAM, 4 KiB aligned (`nvkm_memory_new(INST, 0x1000, ...)`, not zeroed; only 0x200..0x20f used).
2. Build a VM: PD (64 KiB in 128 KiB-page mode) + page tables; `vm_limit = BAR1 PCI length` (`bar/gf100.c:96-103`).
3. Join: write inst+0x200/0x208 (§3.5), `vm_limit-1 = bar_len-1`.
4. Populate PTEs (kind 0, VRAM) for everything the CPU will touch, BAR flush.
5. Enable: `wr32(0x001704, 0x80000000 | (inst_addr >> 12))` (`bar/gf100.c:51-58`).
6. `bar1.wait` = **two** BAR flushes ("NFI why it's twice") (`bar/gf100.c:37-43`, `bar/base.c:109-118`).
7. Disable/handback: `mask(0x001704, 0x80000000, 0)` (`bar/gf100.c:45-49`).
After any later PTE change in the BAR1 VM: BAR flush + TLB invalidate (type 0x5 for a BAR-only VM).
BAR1 MMU faults (fault engine 0x04) are recovered by nouveau by simply re-writing 0x1704 + the two flushes
(`N/nvkm/engine/fifo/gf100.c:572-577`, `bar/base.c:39-47`).

Recommended identity layout: 128 KiB LPTEs, `BAR1 VA X → VRAM X` for `X ∈ [0, bar_len)`; with a shared PD
the channel VA equals the VRAM offset as well (§4.4).

### 4.3 BAR1 state after VBIOS POST (before 0x1704 bit 31 is set)
nouveau gives no explicit statement. Evidence:
- efifb/vesafb drive the firmware framebuffer through BAR1 before nouveau loads, and nouveau's only BAR1 "off"
  operation is clearing bit 31 of 0x1704 (`bar/gf100.c:45-49`), done on fini (`bar/base.c:92-107`).
- nouveau never builds a BAR1 identity map for the console handover.
Conclusion (**UNVERIFIED**): with `0x1704 & 0x80000000 == 0` BAR1 is a linear/physical window, PCI BAR1 offset X → VRAM X.
Test at startup: read 0x1704 (expect bit 31 clear), write a pattern to VRAM X via PRAMIN (§5), read BAR1+X, compare.
The display engine scans out from VRAM directly (through its own ctxdma, not BAR1), so enabling the BAR1 VM never
affects what is on screen — it only changes what CPU writes to BAR1 hit. Build the identity map first, then enable.

### 4.4 Sharing one PD between BAR1 and channels (design option)
Nothing in nouveau ties a PD to a single instance block: `nvkm_vmm_join` just writes the PD address into each
instance block (`vmmgf100.c:341-363`; channels and BARs each call it, `bar/gf100.c:119`, `fifo/chan.c:418-427`).
If the channel VA is chosen as `VA = VRAM offset` (base 0), the BAR1 instance block can point at the same PD with
`limit = bar_len`, and the channel instance blocks with `limit = 2^40`. Invalidate with type 0x1 (no HUB_ONLY).
**UNVERIFIED** on hardware (nouveau always uses separate BAR VMs). Alternative: separate small PD for BAR1.
Note nouveau leaves channel VA page 0 unmapped (start 4 KiB) to catch NULL; with base 0 page 0 is VRAM 0 (VGA area).

### 4.5 BAR3 ("bar2" in nouveau) — optional for this design
`bar/gf100.c:66-81, 113-117`: separate VM + instance block, `vmm_boot` pre-allocates page tables,
`wr32(0x001714, 0x80000000 | (0x40000000 if "NvBar2Halve") | (inst_addr >> 12))`, disable `mask(0x1714, 0x80000000, 0)`,
same double BAR flush. nouveau uses it as the instmem CPU window. Not needed if BAR1 identity + PRAMIN suffice.
Fault engine 0x05 → re-write 0x1714 (`fifo/gf100.c:578-580`).

### 4.6 Current firmware scanout VRAM offset
Display on GF100 is **gt215 (NV50-style EVO)** (`N/nvkm/engine/disp/gt215.c:240-267`), core channel `g94_disp_core`
(`gt215.c:256`) with method→register mirror `g84_disp_core_mthd_head` (`disp/g84.c:247-290`), per-head stride 0x540,
"+0" = assembly (pending) state, "+4" = ARMed (active) state (`disp/nv50.c:405-409, 450-462`):

| core method (head h at +h*0x400) | name (`cl507d.h:234-279`) | mirror register (active = +4) |
|---|---|---|
| 0x0860 | HEAD_SET_OFFSET (ORIGIN = byte offset >> 8) | 0x610a84 + h*0x540 (+4) |
| 0x0868 | HEAD_SET_SIZE (W 14:0, H 30:16) | 0x610b18 + h*0x540 (+4) |
| 0x086c | HEAD_SET_STORAGE (pitch>>8 in 17:8, layout bit 20: 1=pitch) | 0x610b20 + h*0x540 (+4) |
| 0x0870 | HEAD_SET_PARAMS (format 15:8, kind 22:16) | 0x610ac8 + h*0x540 (+4) |
| 0x0874 | HEAD_SET_CONTEXT_DMA_ISO | 0x610a38 + h*0x540 (+4) |

So `scanout_off = rd32(0x610a84 + h*0x540 + 4) << 8`, relative to the ISO ctxdma base (normally VRAM 0).
**UNVERIFIED** for the VBIOS case: while the VBIOS owns the display (`0x610024 & 0x100`, see nouveau's takeover at
`disp/nv50.c:1560-1569`), these EVO mirrors may not describe the VGA/VBE scanout. Primary method: use the
firmware-reported linear framebuffer physical address: `vram_off = fb_phys - pci_bar1_base` (valid while BAR1 is
linear, §4.3); read the EVO mirror only as a cross-check. Do **not** write 0x610024/0x6194e8/0x610010 (that is the
display takeover) if the firmware scanout must stay alive.

---------------------------------------------------------------------------------------------------

## 5. PRAMIN window (BAR0 + 0x700000)

`N/nvkm/subdev/instmem/nv50.c:56-94, 397-401`:
```
base = vram_addr & 0xffffff00000   // 1 MiB aligned (nouveau)
off  = vram_addr & 0x000000fffff
if (cur_base != base) { wr32(0x001700, base >> 16); cur_base = base; }
rd32/wr32(0x700000 + off)
```
- Register granularity: value is `addr >> 16` (64 KiB units); nouveau only ever programs 1 MiB-aligned bases.
- Window size: 1 MiB (BAR0 0x700000–0x7fffff).
- Accesses are **physical VRAM** (no VM); usable before any BAR VM exists — nouveau's instmem uses it for all
  object access until BAR3 is up ("slow" path, `nv50.c:56-100`, `nvkm_bar_bar2_vmm()` returns NULL until bar2 init,
  `bar/base.c:49-59`).
- Upper bits (target) written 0 → VRAM (**UNVERIFIED** layout of other bits; keep them 0).
- After writes: `wmb()` + BAR flush (`0x70000`) before the GPU consumes the data (same release path, `nv50.c:191-199`).
- Invalidate the cached base on suspend/fini (nouveau sets `imem->addr = ~0`, `nv50.c:403-407`).
- Serialise with a lock — one global window.

Bootstrap order: PRAMIN → write BAR1 PD/PT/instance block → enable BAR1 (§4.2) → use BAR1 for bulk.

---------------------------------------------------------------------------------------------------

## 6. PFIFO (GF100)

GF100: 128 channels (`nv50_fifo_chid_nr`, `N/nvkm/engine/fifo/nv50.c:372-375`), one runlist (`gf100_fifo_runl_ctor`,
`fifo/gf100.c:907-924`) serving engines: 0 GR, 1 MSPDEC, 2 MSPPP, 3 MSVLD, 4 CE0, 5 CE1, 15 SW.
No channel groups in hardware on GF100 (`nv04_cgrp`, `fifo/gf100.c:960`; runlist entries are channels only).

### 6.1 Init order (`nvkm_fifo_preinit/oneinit/init`, `N/nvkm/engine/fifo/base.c:139-165, 241-331`)
```
// preinit: reset PFIFO (fifo/base.c:328-331)
mask(0x200, 0x100, 0); mask(0x200, 0x100, 0x100); rd32(0x200)

// oneinit: count PBDMAs (gf100_fifo_runq_nr, fifo/gf100.c:926-936)
save = rd32(0x204); wr32(0x204, 0xffffffff); n = popcount(rd32(0x204)); wr32(0x204, save)   // GF100: 3 → mask 0x7

// oneinit: USERD area, 128 * 0x1000 bytes VRAM, mapped into BAR1 VM (fifo/base.c:305-321)

// init_pbdmas(mask) (gf100_fifo_init_pbdmas, fifo/gf100.c:872-892)
wr32(0x000204, mask)          // "Enable PBDMAs"
wr32(0x002204, mask)
if ((mask & 7) == 7) {        // "Assign engines to PBDMAs"
    wr32(0x002208, ~(1 << 0))  // PGRAPH -> PBDMA0
    wr32(0x00220c, ~(1 << 1))  // PVP    -> PBDMA1
    wr32(0x002210, ~(1 << 1))  // PMSPP  -> PBDMA1
    wr32(0x002214, ~(1 << 1))  // PMSVLD -> PBDMA1
    wr32(0x002218, ~(1 << 2))  // PCE0   -> PBDMA2
    wr32(0x00221c, ~(1 << 1))  // PCE1   -> PBDMA1
}
mask(0x002a04, 0xbfffffff, 0xbfffffff)    // meaning UNVERIFIED

// per PBDMA i (gf100_runq_init, fifo/gf100.c:352-360)
mask(0x04013c + i*0x2000, 0x10000100, 0)
wr32(0x040108 + i*0x2000, 0xffffffff)     // INTR ack
wr32(0x04010c + i*0x2000, 0xfffffeff)     // INTREN

// gf100_fifo_init (fifo/gf100.c:894-905)
mask(0x002200, 0x00000001, 0x00000001)    // PFIFO enable (name UNVERIFIED)
wr32(0x002254, 0x10000000 | (userd_bar1_va >> 12))   // USERD "BAR1 polling area" base (bit 28 = enable, UNVERIFIED)
wr32(0x002100, 0xffffffff)                // ack all PFIFO_INTR
wr32(0x002140, 0x7fffffff)                // PFIFO_INTR_EN: all except bit31 (non-stall), enabled on demand
wr32(0x002628, 0x00000001)                // "ENGINE_INTR_EN" (non-stall source bit 0)
// then allow PMC stall bit 0x100 (0x640) if using interrupts
```

### 6.2 Channel instance block (4 KiB, 4 KiB aligned, zeroed) — `fifo/gf100.c:84-158`, `fifo/chan.c:408-478`
Order in `nvkm_chan_new_`: alloc+zero inst (`chan.c:409`), VM join (`chan.c:418-427`), pick chid, USERD clear,
RAMFC write (`chan.c:470-478`).

VM fields: inst+0x200..0x20f (§3.5).

RAMFC, `gf100_chan_ramfc_write` (`fifo/gf100.c:84-109`) — offsets into the instance block:
| off | value | meaning |
|---|---|---|
| 0x08 | lower_32(userd) | USERD address (VRAM physical: `nvkm_memory_addr(userd.mem) + id*0x1000`) |
| 0x0c | upper_32(userd) | |
| 0x10 | 0x0000face | UNVERIFIED |
| 0x30 | 0xfffff902 | UNVERIFIED |
| 0x48 | lower_32(gpfifo_va) | GPFIFO ring base, channel VA |
| 0x4c | upper_32(gpfifo_va) \| (log2(gpfifo_bytes/8) << 16) | ring size as log2(#entries) |
| 0x54 | 0x00000002 | UNVERIFIED |
| 0x84 | 0x20400000 | UNVERIFIED |
| 0x94 | 0x30000000 \| 0xfff | 0xfff = `devm` (`gf100_chan_ramfc.devm`, `:111-115`) — engine/subdevice mask, UNVERIFIED |
| 0x9c | 0x00000100 | UNVERIFIED |
| 0xa4 | 0x1f1f1f1f | UNVERIFIED |
| 0xa8 | 0x1f1f1f1f | UNVERIFIED |
| 0xac | 0x0000001f | UNVERIFIED |
| 0xb8 | 0xf8000000 | UNVERIFIED |
| 0xf8 | 0x10003080 | nouveau comment "0x002310" (shadow of that PFIFO register) |
| 0xfc | 0x10000010 | nouveau comment "0x002350" |
No RAMHT pointer, no push ctxdma (gf100 RAMFC has no `.ctxdma`), no semaphore fields in RAMFC.

Engine context pointers, `gf100_ectx_bind` (`fifo/gf100.c:160-187`):
```
GR:     inst+0x210 = lower_32(ctx_va | 4), inst+0x214 = upper_32(ctx_va)
CE0:    inst+0x230/0x234     CE1: inst+0x240/0x244      (0x230 + inst*0x10)
MSPDEC: 0x250   MSPPP: 0x260   MSVLD: 0x270
```
`ctx_va` = channel-VM address of the engine context (mapped with 4 KiB pages, `gf100_ectx_ctor` `:189-199`);
bit 2 is set by nouveau for a valid pointer (meaning of bit 2 UNVERIFIED, write it as nouveau does); 0 = no context.
GR golden context content: see `nv-fermi-gr.md`.

### 6.3 USERD — `fifo/gf100.c:117-139`, `fifo/base.c:305-321`, Mesa `cl906f.h:49-66`
- Size/stride **0x1000 per channel**, 128 channels → one 512 KiB block in VRAM; channel n at `+n*0x1000`.
- The block must be mapped in the BAR1 VM; its **BAR1 VA** goes to `0x2254` (>>12, 4 KiB aligned), its **VRAM
  address** (+n*0x1000) goes to RAMFC 0x08/0x0c. With the BAR1 identity map both numbers are the same.
- CPU accesses USERD through BAR1: nouveau maps PCI `BAR1 + chan->userd.base` = `BAR1 + n*0x1000`
  (`N/nvkm/engine/fifo/uchan.c:255-269`) — note this **omits** the BAR1 VA from 0x2254, i.e. nouveau implicitly relies on the
  USERD block being the first BAR1 allocation (VA 0). For us: CPU address = `BAR1 + userd_bar1_va + n*0x1000`.
  **UNVERIFIED** that a non-zero 0x2254 VA works; if it does not, USERD must sit at BAR1 VA 0 (conflicts with
  identity-mapping the scanout at VRAM 0 — then map BAR1 VA [0, 512 KiB) to the USERD block instead of identity).
- **UNVERIFIED** whether PFIFO notices a GP_PUT update written via PRAMIN/another path; always write GP_PUT through
  the BAR1 polling area.
- Layout (Nv906fControl, `M/src/nouveau/headers/nvidia/classes/cl906f.h:49-66`):
  | off | field |
  |---|---|
  | 0x40 | Put (DMA put, legacy) |
  | 0x44 | Get (read only) |
  | 0x48 | Reference (written by SET_REFERENCE, read only) |
  | 0x4c | PutHi |
  | 0x50 | SetReferenceThreshold |
  | 0x58 / 0x5c | TopLevelGet / TopLevelGetHi (bit31 of hi = valid, `N/nvif/chan506f.c:40-55`) |
  | 0x60 | GetHi |
  | 0x88 | **GP_GET** (read only) |
  | 0x8c | **GP_PUT** |
- Clear before use (`gf100_chan_userd_clear`, `fifo/gf100.c:117-132`): zero 0x40, 0x44, 0x48, 0x4c, 0x50, 0x58, 0x5c, 0x60, 0x88, 0x8c.

### 6.4 Bind, enable, runlist
Channel bring-up order `nvkm_uchan_init` (`fifo/uchan.c:285-299`): bind → allow(start) → insert(runlist update).
```
// bind (gf100_chan_bind, fifo/gf100.c:76-82)
wr32(0x003000 + id*8, 0xc0000000 | (inst_addr >> 12))      // bits 31:30 meaning UNVERIFIED (valid / VRAM target)
// start (gf100_chan_start, :54-60)
wr32(0x003004 + id*8, 0x001f0001)                          // bit0 = enable; 0x001f0000 meaning UNVERIFIED
// stop (gf100_chan_stop, :46-52)
mask(0x003004 + id*8, 0x00000001, 0)
// unbind (gf100_chan_unbind, :64-74): nouveau first services engine (non-stall) intr, then
wr32(0x003000 + id*8, 0)
```
Runlist (`gf100_runl`, `fifo/gf100.c:369-437`; builder `nv50_runl_update/alloc/wait`, `fifo/nv50.c:224-326`):
- Memory: VRAM (target 0) or SYS non-coherent (target 3), **4 KiB aligned**; entry = 8 bytes:
  `dword0 = chid`, `dword1 = 0x00000004` (`gf100_runl_insert_chan`, `:418-423`, meaning of 4 UNVERIFIED).
- Submit (`gf100_runl_commit`, `:399-416`):
  ```
  wr32(0x002270, (target << 28) | (runlist_addr >> 12))
  wr32(0x002274, 0x01f00000 | entry_count)     // 0x01f00000 meaning UNVERIFIED
  ```
- Completion: wait until `!(rd32(0x00227c) & 0x00100000)` (`gf100_runl_pending`, `:393-397`), timeout 10 s
  (`nv50_runl_wait`, `nv50.c:224-235`; `nvkm_runl_update_locked` waits after every update, `runl.c:271-278`).
- Do not rewrite runlist memory while a submission is pending: nouveau double-buffers by rotating a
  4 KiB-aligned segment and waits before rewinding (`nv50_runl_alloc`, `nv50.c:254-282`).
- Block/allow scheduling of engines: `mask(0x002630, engm, engm)` / `mask(0x002630, engm, 0)` (`:381-391`;
  nouveau blocks with `engm = ~0`, `runl.c:295-306`).
- Preempt one channel: `wr32(0x002634, chid)`; wait `!(rd32(0x002634) & 0x00100000)` (`:40-44, 369-373`, `chan.c:136-146`).
- Engine status: `rd32(0x002640 + engn*4)`: busy 0x10000000, save 0x00100000, chsw flags 0x4000/0x1000, chid 6:0 (`:246-259`).

### 6.5 GPFIFO entry (8 bytes) — `M/.../cl906f.h:136-160`, `N/nvif/chan506f.c:14-32`
```
entry0 = pb_va & 0xfffffffc            // bits 31:2 GET (address); bit0 FETCH(0 = unconditional), bit1 NO_CONTEXT_SWITCH
entry1 = (pb_va >> 32) & 0xff          // bits 7:0  GET_HI
       | (0 << 8)                      // bit 8 PRIV (0 user, 1 kernel)
       | (0 << 9)                      // bit 9 LEVEL (0 MAIN, 1 SUBROUTINE); nouveau sets 1 for non-"main" pushes
       | ((len_bytes >> 2) << 10)      // bits 30:10 LENGTH in dwords (max 2^21-1)
       | (0 << 31)                     // bit 31 SYNC (1 = wait); nouveau uses it as "no_prefetch"
```
Ring size must be a power of two entries (`log2` in RAMFC 0x4c). nouveau: pushbuf 64 KiB + GPFIFO 0x2000 bytes
(1024 entries) directly after it in the same BO (`N/nouveau_chan.c:282-295, 316-322`).

### 6.6 Kick (no doorbell register on GF100)
```
write pushbuffer dwords (BAR1 WC)
write GPFIFO entry at ring[put]
sfence / wmb; then a dummy read from BAR1 (nouveau's legacy WRITE_PUT does mb(); rd32(pushbuf[0]) — N/nouveau_dma.h:81-85)
put = (put + 1) & (entries - 1)
write32(BAR1 + userd_va + id*0x1000 + 0x8c, put)     // nvif_chan506f_gpfifo_kick, N/nvif/chan506f.c:7-12
```
Free space: `free = GP_GET(0x88) - cur - 1 (mod entries)` (`N/nvif/chan.c:79-90`).
Pushbuffer consumption: TopLevelGet 0x58/0x5c when bit31 of 0x5c set (`chan506f.c:40-55`), or use a semaphore
release as "GET" marker (nouveau 906F does this: `N/nvif/chan906f.c:46-63`).

---------------------------------------------------------------------------------------------------

## 7. Pushbuffer format (Fermi)

### 7.1 Method header — `M/src/nouveau/headers/nvidia/classes/cl906f.h:161-215`, Mesa `nvc0_winsys.h:65-88`
```
bits 11:0   method address in dwords (method_byte_offset >> 2)
bits 15:13  subchannel (0..7)
bits 28:16  count (13 bits) — or 13-bit immediate data for IMMD
bits 31:29  opcode (SEC_OP)
```
| opcode | header | meaning |
|---|---|---|
| 1 | `0x20000000 \| count<<16 \| subc<<13 \| mthd>>2` | INC_METHOD: count data dwords to mthd, mthd+4, … |
| 3 | `0x60000000 \| …` | NON_INC_METHOD: all data to the same method |
| 4 | `0x80000000 \| data<<16 \| subc<<13 \| mthd>>2` | IMMD_DATA_METHOD: data (< 0x2000) in the header, no payload |
| 5 | `0xa0000000 \| …` | ONE_INC: first dword to mthd, rest to mthd+4 |
| 0 | TERT_OP bits 17:16 | GRP0: 0 = old-style inc (ADDRESS_OLD 12:2, COUNT_OLD 28:18), 1/2/3 = SET/STORE/USE_SUB_DEV_MASK |
| 7 | | END_PB_SEGMENT |
`0x00000000` = NOP dword (`NV906F_DMA_NOP`).

### 7.2 Subchannel binding (SET_OBJECT, no RAMHT on Fermi)
- Host method `0x0000 SET_OBJECT`: `NVCLASS` bits 15:0, `ENGINE` bits 20:16 (`ENGINE_SW = 0x1f`)
  (`cl906f.h:69-72`).
- Data = class id; for GR classes ENGINE = 0. Mesa: `BEGIN_NVC0(push, SUBC_x(NV01_SUBCHAN_OBJECT), 1); PUSH_DATA(oclass)`
  (`M/src/gallium/drivers/nouveau/nvc0/nvc0_screen.c:887-888, 920-921, 969-970`). Kernel nouveau names its objects
  `oclass | (engine << 16)` and pushes that handle (`N/nouveau_bo.c:1046-1048`, `nouveau_bo9039.c:96`); engine ids match
  the runlist engine numbering (CE0 = 4 with class 0x90B5, CE1 = 5 with class 0x90B8, `nouveau_bo.c:1023-1024`).
- No RAMHT/ctxdma objects exist on GF100 FIFO (gf100 RAMFC has no RAMHT pointer; `gf100_chan_ramfc` has no `.ctxdma`).
  The kernel-side "object" for a GR class only exists to make sure the channel has a GR context bound (§6.2).
- Conventional Mesa assignment (`nvc0_winsys.h:41-60`): subc 0 = 3D (0x9097), 1 = compute (0x90C0), 2 = M2MF (0x9039),
  3 = 2D (0x902D), 4 = copy, 7 = SW. Avoid subc 7/SW class (0x906E) — SW methods are emulated by the nouveau kernel
  through the EMPTY_SUBC PBDMA interrupt (`fifo/gf100.c:326-331`).
- Methods 0x0000–0x00FF are host (906F) methods, accepted on any subchannel (nouveau uses subc 0,
  `N/include/nvif/push906f.h:9`); methods ≥ 0x100 go to the object bound on that subchannel.
  A method on a subchannel with no object → PBDMA intr EMPTY_SUBC (0x00800000).

### 7.3 Host (906F) methods — `M/.../cl906f.h:69-135` (nouveau trimmed copy `N/include/nvhw/class/cl906f.h`)
| mthd | name | fields |
|---|---|---|
| 0x0000 | SET_OBJECT | NVCLASS 15:0, ENGINE 20:16 |
| 0x0004 | ILLEGAL | |
| 0x0008 | NOP | |
| 0x0010 | SEMAPHOREA | OFFSET_UPPER 7:0 (VA bits 39:32) |
| 0x0014 | SEMAPHOREB | OFFSET_LOWER 31:2 (VA bits 31:2, 4-byte aligned) |
| 0x0018 | SEMAPHOREC | PAYLOAD 31:0 |
| 0x001c | SEMAPHORED | OPERATION 3:0: 1 ACQUIRE (==), 2 RELEASE, 4 ACQ_GEQ, 8 ACQ_AND; ACQUIRE_SWITCH 12 (1 = allow channel switch while waiting); RELEASE_WFI 20 (**0 = EN**, 1 = DIS); RELEASE_SIZE 24 (0 = 16 BYTE, 1 = 4 BYTE) — writing D triggers the operation |
| 0x0020 | NON_STALL_INTERRUPT | HANDLE (any value) |
| 0x0024 | FB_FLUSH | |
| 0x0028 | MEM_OP_A | OPERAND_LOW 31:2 / TLB_INVALIDATE_ADDR 29:2, TARGET 31:30 |
| 0x002c | MEM_OP_B | OPERAND_HIGH 7:0, OPERATION 31:27: 5 SYSMEMBAR_FLUSH, 6 SOFT_FLUSH, 9 MMU_TLB_INVALIDATE, 0xd L2_PEERMEM_INVALIDATE, 0xe L2_SYSMEM_INVALIDATE, 0xf L2_CLEAN_COMPTAGS, 0x10 L2_FLUSH_DIRTY; TLB_INVALIDATE_PDB bit0 (0 ONE, 1 ALL), _GPC bit1 (0 ENABLE) |
| 0x0050 | SET_REFERENCE | COUNT → USERD 0x48 |
| 0x007c | CRC_CHECK | |
| 0x0080 | YIELD | OP 1:0 |
There is **no host WFI method** on 906F (nor A06F). Wait-for-idle = `SEMAPHORED.RELEASE_WFI = EN`, or the GR class
method `WAIT_FOR_IDLE 0x0110` on the 2D/3D/M2MF subchannel (`M/.../cl9097.h:52`, `cl902d.h:248`, `cl9039.h:51`).

### 7.4 CPU-visible fence in VRAM (nouveau's Fermi scheme)
nouveau: fence buffer in VRAM, 16 bytes per channel (`N/nv84_fence.c:214-224, 90, 109`); emit (`N/nvc0_fence.c:34-55`):
```
SEMAPHOREA = upper_32(fence_va) & 0xff
SEMAPHOREB = lower_32(fence_va)
SEMAPHOREC = seq
SEMAPHORED = RELEASE(2) | RELEASE_WFI_EN(0<<20) | RELEASE_SIZE_16BYTE(0<<24)   = 0x00000002
NON_STALL_INTERRUPT = 0
```
as one INC header: `0x20000000 | (5 << 16) | (0 << 13) | (0x10 >> 2)` followed by 5 dwords.
Wait (`nvc0_fence.c:57-75`): `SEMAPHORED = ACQ_GEQ(4) | ACQUIRE_SWITCH_ENABLED(1<<12)` = 0x00001004.
CPU side: read dword 0 of the 16-byte slot through an **uncached** BAR1 mapping (`nouveau_bo_rd32`, `nv84_fence.c:109`),
compare `(s32)(value - seq) >= 0`. In 16-byte mode the GPU also writes a timestamp in the remaining bytes
(**UNVERIFIED** exact layout; only read dword 0). Keep the slot 16-byte aligned.
Alternative engine-side (after rendering, per pipeline stage) fence: 3D class `SET_REPORT_SEMAPHORE_A..D`
(0x1b00–0x1b0c, `M/.../cl9097.h:3131-3202`; GR agent).

---------------------------------------------------------------------------------------------------

## 8. Minimal interrupt / error handling so a channel does not stall

PFIFO_INTR = 0x002100 (write-1-to-clear), PFIFO_INTR_EN = 0x002140. Handler `gf100_fifo_intr`, `fifo/gf100.c:805-870`:

| bit | nouveau action |
|---|---|
| 0x00000001 | log `rd32(0x00252c)`; ack 0x2100 bit (name UNVERIFIED) |
| 0x00000100 | SCHED_ERROR: code = `rd32(0x00254c) & 0xff` (0x0a = CTXSW_TIMEOUT → recovery, `:617-693`); ack |
| 0x00010000 | log `rd32(0x00256c)`; ack |
| 0x01000000 | log `rd32(0x00258c)`; ack |
| 0x10000000 | **MMU fault**: `units = rd32(0x00259c)`; per set bit u: read fault regs, then `wr32(0x00259c, 1<<u)` (`:719-730`); nouveau does not write 0x2100 for this bit |
| 0x20000000 | **PBDMA intr**: `m = rd32(0x0025a0)`; per PBDMA i: service (below) then `wr32(0x0025a0, 1<<i)` (`:732-748`) |
| 0x40000000 | RUNLIST: `r = rd32(0x002a00)`; ack bit 0x10000000 (runlist event) and log/ack the rest by writing back (`:750-766`) |
| 0x80000000 | ENGINE / non-stall: `m = rd32(0x0025a4)`; per unit u: `i = rd32(0x0025a8 + u*4)`, write it back; each nibble bit0 = NON_STALL_INTERRUPT event, other bits are errors → `mask(0x002628, bits, 0)` (`:768-803`) |
| others | log, `mask(0x2140, stat, 0)`, ack |

PBDMA service (`gf100_runq_intr`, `fifo/gf100.c:309-350`), base `0x040000 + i*0x2000`:
```
mask = rd32(+0x10c); stat = rd32(+0x108) & mask
addr = rd32(+0x0c0)  // subc = (addr >> 16) & 7, mthd = addr & 0x3ffc
data = rd32(+0x0c4); chid = rd32(+0x120) & 0x7f
named bits: 0x00200000 ILLEGAL_MTHD, 0x00800000 EMPTY_SUBC
if (stat & 0xc67fe000): channel error → disable channel (0x3004 bit0 = 0) + preempt (0x2634)
wr32(+0x0c0, 0x80600008)   // nouveau's method reset value (meaning UNVERIFIED; effectively replaces the faulting method)
wr32(+0x108, stat)
```

MMU fault decode (`gf100_fifo_intr_mmu_fault_unit`, `fifo/gf100.c:695-717`), unit u:
```
inst  = rd32(0x002800 + u*0x10) << 12      // faulting instance block (channel inst / BAR inst)
va    = rd32(0x002808 + u*0x10) << 32 | rd32(0x002804 + u*0x10)
type  = rd32(0x00280c + u*0x10)
    reason = type & 0xf          // 0 PT_NOT_PRESENT, 1 PT_TOO_SHORT, 2 PAGE_NOT_PRESENT, 3 VM_LIMIT_EXCEEDED,
                                 // 4 NO_CHANNEL, 5 PAGE_SYSTEM_ONLY, 6 PAGE_READ_ONLY, 0xa COMPRESSED_SYSRAM, 0xc INVALID_STORAGE_TYPE
    hub    = (type >> 6) & 1;  access = (type >> 7) & 1 (0 READ, 1 WRITE)
    client = (type >> 8) & 0x1f; gpc = (type >> 24) & 0x1f
unit (engine) ids: 0x00 PGRAPH, 0x03 PEEPHOLE, 0x04 BAR1, 0x05 BAR3, 0x07 PFIFO, 0x10 MSVLD, 0x11 MSPPP,
                   0x13 PCOUNTER, 0x14 MSPDEC, 0x15 CE0, 0x16 CE1, 0x17 PMU      (fifo/gf100.c:467-482)
hub clients: 0x01 PCOPY0, 0x02 PCOPY1, 0x04 DISPATCH, 0x05 CTXCTL, 0x06 PFIFO, 0x07 BAR_READ, 0x08 BAR_WRITE, 0x0b PVP,
             0x0c PMSPPP, 0x0d PMSVLD, 0x11 PCOUNTER, 0x12 PMU, 0x14 CCACHE, 0x15 CCACHE_POST     (:498-515)
gpc clients: 0x01 TEX, 0x0c ESETUP, 0x0e CTXCTL, 0x0f PROP                                            (:517-524)
```
Recovery (`gf100_fifo_mmu_fault_recover`, `:533-605`; `nvkm_runl_rc`, `runl.c:57-129`):
- BAR1 fault → rewrite 0x1704 + 2 BAR flushes; BAR3 fault → rewrite 0x1714; PEEPHOLE → `mask(0x1718, 0, 0)`.
- Channel fault: block runlist (`0x2630 |= ~0`), disable the channel (0x3004 bit0 = 0), remove it from the runlist,
  reset the engine(s) still on that channel (PMC 0x200 pulse, e.g. GR bit 12 — then GR must be re-initialised),
  submit runlist, `fault_clear` = `mask(0x00262c, 0, 0)` (read + write back), unblock (`0x2630 &= ~engm`), wait 0x227c.
- CTXSW_TIMEOUT recovery forces an MMU fault on the engine: `mask(0x2140, 0x100, 0)`, `wr32(0x2100, 0x100)`,
  `wr32(0x002a30 + engn*4, 0x100 | fault_id)`; the fault is recognised via `0x002a30` bit 8 and cleared with
  `mask(0x2a30+engn*4, 0x100, 0)` + re-enable `0x2140` bit 8 (`:201-235`).

For a first implementation polling is sufficient: after each submission poll the fence; on timeout dump 0x2100,
0x259c (+fault regs), 0x25a0 (+PBDMA regs), 0x2640.., 0x1100/0x9084/0x9088 (BUS), 0x121c58 (PRIVRING), and the
GR status registers (GR agent).

GPU reset status, as implemented (`fifo.cc`, `accel_lost`): requests are the semaphore fences (`chan.seq`,
RELEASE_WFI, so a passed fence means the engines finished), engine 0. Work after the newest fence completes with
seq + 1, and `chan.work_count` changes with every push, not with fences. A fence timeout (also at a ring wrap)
or a full GPFIFO gives the channel up without recovery, drops the 2D, 3D and pipe hooks and reports
{ok = false, hung = fence value + 1, last = seq} once. Unfenced work takes seq + 1 first, and every fence counts
as reached afterwards.

---------------------------------------------------------------------------------------------------

## 9. GF100-specific pitfalls / open questions

1. **Sysmem flush page `0x100c10`** (`fb/gf100.c:80-87`): nouveau points it at a host DMA page. It is used for
   SYSMEMBAR-type flushes. With a VRAM-only design, read the VBIOS value first; if it is 0 the GPU could DMA to host
   physical page 0 on such a flush. Safest: give it one dedicated 4 KiB host page (below 2^40) anyway, or keep PCI
   bus mastering disabled (then MSI cannot be used → legacy INTx or polling). Avoid `MEM_OP_B SYSMEMBAR_FLUSH` and
   sysmem apertures. **UNVERIFIED** which operations touch it.
2. PDE VRAM aperture = 1, PTE VRAM aperture = 0, instance-block PDB aperture = 0, invalidate PDB aperture = 0 (§3).
3. Big-page size is global (`0x100c80` bit 0) and must agree with LTC `0x17e8c0` bit 1 and the PD geometry; nouveau
   default for GF100 is 128 KiB.
4. BAR1/BAR3 updates need the BAR flush `0x70000` — **twice** after enabling (`bar/gf100.c:37-43`) — and HUB_ONLY
   TLB invalidates for BAR-only VMs.
5. USERD stride is 4 KiB on GF100 (Kepler differs); 0x2254 is a BAR1 *virtual* address; nouveau's CPU mapping
   assumes that VA is 0 (§6.3).
6. Display is **gt215/NV50 EVO** (`0x61xxxx`, head stride 0x540 for the method mirrors) — GF119/GF117 use the
   gf119 display with a completely different register map. Do not port GF119 display code.
7. GF100 has 3 PBDMAs, 2 CEs, 128 channels, one runlist, no TSG/channel-group entries (Kepler+: 4096 channels,
   per-engine runlists, different runlist format `0x2270`-equivalents at other addresses).
8. FBPA probing: GF100 one FBPA per FBP (`gf100_ram_probe_fbp_amount`); GF108-class needs `gf108_ram_probe_fbp_amount`.
9. PRIV ring: `gf100_privring` (GF117/GF119 differ). No ring start needed on a POSTed card.
10. No host WFI method; use semaphore RELEASE_WFI or class 0x0110.
11. No RAMHT; SET_OBJECT takes the class id directly; subchannel methods without an object → EMPTY_SUBC.
12. Never reset the display via 0x200 and never perform the display takeover (`0x610024` bit 8 handshake) if the
    firmware console must survive.
13. Blocklinear / Z surfaces need non-zero kinds (§3.4) — plan kind-alias VA windows in the "one linear VA" design.
14. Last 1 MiB of VRAM is reserved by nouveau ("vbios etc") and first 256 KiB ("vga memory") — keep both out of the allocator.

Open questions summary (all **UNVERIFIED** in nouveau): BAR1 linear before 0x1704 enable (§4.3); non-zero USERD BAR1 VA
(§6.3); PFIFO detection of GP_PUT not written via BAR1; behaviour/need of 0x100c10 without sysmem; tag RAM
requirement without compression; blocklinear through kind 0; sharing one PD between BAR1 and channel VMs;
validity of the EVO mirror registers while the VBIOS owns the display; meanings of the RAMFC magic constants,
`0x3000` bits 31:30, `0x3004` value 0x001f0001, runlist dword1 = 4, `0x2274` bits 0x01f00000, `0x2a04`, `0x2200`.
