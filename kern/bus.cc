// Microkernel: PCI, Device Tree, and ISA bus enumeration and DMA control
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"

#include "hw/amd_fch_pm.h"

namespace kern_int {


// False once the firmware has switched the function off or it was unplugged.
bool pci_responds(const PciDevice& d) {
    return !g_hal->pci_read32 || (g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegVendorId) & 0xFFFFu) != 0xFFFFu;
}

// Takes a vector of the boot CPU, or of another running one once those are used up.
bool alloc_msi(hal::MsiRoute* out) {
    if (!g_hal->msi_alloc) return false;
    if (g_hal->msi_alloc(g_boot->boot_cpu_id, out)) return true;
    for (const uint32_t cpu : g_online_cpus) {
        if (cpu != g_boot->boot_cpu_id && g_hal->msi_alloc(cpu, out)) return true;
    }
    return false;
}

// Masks or unmasks an MSI source (kern lock held); config writes are single ECAM accesses on PCIe hosts
void msi_set_masked(IrqLine& line, bool masked) {
    if (line.msi == kMsiNone || line.msi_masked == masked) return;
    line.msi_masked = masked;
    if (line.msi == kMsiX) {
        line.msix_ctrl[0] = (line.msix_ctrl[0] & ~1u) | (masked ? 1u : 0u);
        return;
    }
    const uint32_t v = g_hal->pci_read32(line.msi_bus, line.msi_slot, line.msi_func, line.msi_reg);
    if (line.msi == kMsiPerVector) {
        g_hal->pci_write32(line.msi_bus, line.msi_slot, line.msi_func, line.msi_reg, masked ? v | 1u : v & ~1u);
        return;
    }
    const uint32_t en = 1u << 16; // MSI Enable: without mask bits interrupts are lost while it is off
    g_hal->pci_write32(line.msi_bus, line.msi_slot, line.msi_func, line.msi_reg, masked ? v & ~en : v | en);
}

// The MSI irq of d, masked until a driver claims it; lines that cannot be recorded stay unprotected and open
void msi_record(const PciDevice& d, uint32_t irq, MsiMask kind, uint16_t reg, volatile uint32_t* msix_ctrl) {
    if (!g_irq_lines.reserve(irq + 1u)) return;
    IrqLine& line = g_irq_lines[irq];
    line.msi = kind, line.msi_masked = line.msi_logged = line.msi_storm = false, line.unserviced = 0;
    line.msi_bus = d.bus, line.msi_slot = d.slot, line.msi_func = d.func, line.msi_reg = reg, line.msix_ctrl = msix_ctrl;
    if (line.claims.empty()) msi_set_masked(line, true);
}

bool pci_configure_msi(PciDevice& d) {
    if (!g_hal->pci_read32 || !g_hal->pci_write32) return false;
    if (d.hdr_type != 0 || d.cls == abi::kPciClassBridge || d.vendor == abi::kPciVendVirtio) {
        return false;
    }
    hal::MsiRoute route{};
    // The Optane side of the H10 stops completing reads with MSI. Both functions share a PCI ID.
    const bool h10 = d.vendor == abi::kPciVendIntel && d.device == abi::kPciDevIntelOptaneH10;
    const bool has_msi = d.msi_cap >= 0x40u && d.msi_cap <= 0xF0u;
    if (has_msi && !h10) {
        const uint32_t mc = g_hal->pci_read32(d.bus, d.slot, d.func, d.msi_cap) >> 16;
        const bool is64 = (mc & (1u << 7)) != 0u;
        if (!alloc_msi(&route)) return false;
        if (d.usb_hotplug && !g_irq_lines.reserve(route.irq + 1u)) {
            g_hal->msi_free(route.irq);
            return false;
        }
        if (!is64 && (route.addr >> 32) != 0) {
            g_hal->msi_free(route.irq);
            return false;
        }
        // PCIe forbids enabling MSI and MSI-X simultaneously: explicitly disable MSI-X first.
        if (d.msix_cap >= 0x40u && d.msix_cap <= 0xF0u) {
            const uint32_t mx = g_hal->pci_read32(d.bus, d.slot, d.func, d.msix_cap);
            if ((mx & (1u << 31)) != 0u) {
                g_hal->pci_write32(d.bus, d.slot, d.func, d.msix_cap, mx & ~(1u << 31));
            }
        }
        const uint32_t w0 = g_hal->pci_read32(d.bus, d.slot, d.func, d.msi_cap);
        const bool has_pvm = (mc & (1u << 8)) != 0u;
        g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 4u), static_cast<uint32_t>(route.addr));
        if (is64) {
            g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 8u), static_cast<uint32_t>(route.addr >> 32));
            g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 12u), route.data);
            if (has_pvm && d.msi_cap <= 0xECu) {
                g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 16u), 0u);
            }
        } else {
            g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 8u), route.data);
            if (has_pvm && d.msi_cap <= 0xF0u) {
                g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 12u), 0u);
            }
        }
        const uint32_t new_mc = (mc & ~(0x7u << 4)) | 1u; // 1 vector (MME=0) + MSI Enable
        g_hal->pci_write32(d.bus, d.slot, d.func, d.msi_cap, (w0 & 0xFFFFu) | (new_mc << 16));
        const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand);
        const uint32_t new_cmd = (cmd & 0xFFFFu) | (1u << 10); // Disable legacy INTx
        g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, new_cmd);
        d.cmd = static_cast<uint16_t>(new_cmd);
        d.irq = route.irq;
        d.msi_enabled = 1u;
        d.msi_kind = 1u;
        d.msi_addr = route.addr;
        d.msi_data = route.data;
        // Mask Bits at cap+0x0C (32-bit address) or cap+0x10 (64-bit)
        const uint16_t mask_reg = static_cast<uint16_t>(d.msi_cap + (is64 ? 16u : 12u));
        if (has_pvm && mask_reg <= 0xFCu) msi_record(d, route.irq, kMsiPerVector, mask_reg, nullptr);
        else msi_record(d, route.irq, kMsiEnableOnly, d.msi_cap, nullptr);
        return true;
    }
    if (d.msix_cap >= 0x40u && d.msix_cap <= 0xF0u && g_hal->map_mmio) {
        const uint32_t tbl = g_hal->pci_read32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msix_cap + 4u));
        const uint8_t bir = static_cast<uint8_t>(tbl & 0x7u);
        const uint32_t toff = tbl & ~0x7u;
        const uint64_t bar_pa = (bir < abi::kPciNumBars && (d.bars[bir].flags & abi::kPciBarIo) == 0u)
                              ? d.bars[bir].addr : 0ULL;
        auto* ent = bar_pa != 0 && static_cast<uint64_t>(toff) + 16u <= d.bars[bir].size ? static_cast<volatile uint32_t*>(g_hal->map_mmio(g_boot->pci_mem_phys + bar_pa + toff, 16)) : nullptr;
        if (ent) {
            if (!alloc_msi(&route)) return false;
            if (d.usb_hotplug && !g_irq_lines.reserve(route.irq + 1u)) {
                g_hal->msi_free(route.irq);
                return false;
            }
            const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand);
            const uint32_t new_cmd = (cmd & 0xFFFFu) | abi::kPciCmdMemSpace | (1u << 10);
            g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, new_cmd);
            d.cmd = static_cast<uint16_t>(new_cmd);
            if (has_msi) {
                const uint32_t v = g_hal->pci_read32(d.bus, d.slot, d.func, d.msi_cap);
                if (v & (1u << 16)) g_hal->pci_write32(d.bus, d.slot, d.func, d.msi_cap, v & ~(1u << 16));
            }
            ent[3] = 1u; // mask vector 0 while updating its address and data
            ent[0] = static_cast<uint32_t>(route.addr);
            ent[1] = static_cast<uint32_t>(route.addr >> 32);
            ent[2] = route.data;
            ent[3] = 0u; // Unmask vector 0
            const uint32_t w0 = g_hal->pci_read32(d.bus, d.slot, d.func, d.msix_cap);
            const uint32_t mc = ((w0 >> 16) & 0xFFFFu) & ~(1u << 14); // Clear Function Mask
            g_hal->pci_write32(d.bus, d.slot, d.func, d.msix_cap, (w0 & 0xFFFFu) | ((mc | (1u << 15)) << 16));
            d.irq = route.irq;
            d.msi_enabled = 1u;
            d.msi_kind = 2u;
            d.msi_addr = route.addr;
            d.msi_data = route.data;
            msi_record(d, route.irq, kMsiX, 0u, ent + 3);
            return true;
        }
    }
    return false;
}

// usb-srv survives unplug. Retire its exclusive claim and any deferred
// unmask before returning the vector. Never touch a vanished MSI-X table.
void pci_release_usb_msi(PciDevice& d, Task& owner) {
    if (!d.msi_enabled || !g_hal->msi_free || d.irq >= g_irq_lines.size()) return;
    IrqLine& line = g_irq_lines[d.irq];
    if (!line.msi || line.claims.size() > 1 || (!line.claims.empty() && line.claims[0].slot != owner.slot)) return;
    if (pci_responds(d)) {
        const uint16_t reg = line.msi == kMsiX ? d.msix_cap : d.msi_cap;
        const uint32_t bit = line.msi == kMsiX ? (1u << 31) : (1u << 16);
        const uint32_t v = g_hal->pci_read32(d.bus, d.slot, d.func, reg);
        g_hal->pci_write32(d.bus, d.slot, d.func, reg, v & ~bit);
    }
    for (size_t i = 0; i < owner.irqs.size(); ++i) {
        if (owner.irqs[i] == d.irq) { owner.irqs.erase(i); break; }
    }
    if (line.held) {
        for (size_t i = 0; i < g_held_irqs.size(); ++i) {
            if (g_held_irqs[i] == d.irq) { g_held_irqs.erase(i); break; }
        }
    }
    line.claims.release();
    line = IrqLine{};
    g_hal->msi_free(d.irq);
    d.irq = 0;
    d.msi_enabled = 0;
}

// The R5C832 can route the shared slot to a proprietary MMC controller.
// Switch to SDHCI before probing siblings, since the remaining functions
// move down by one when MMC disappears. See Linux drivers/pci/quirks.c,
// ricoh_mmc_fixup_r5c832.
static void ricoh_route_sd(uint8_t bus, uint8_t slot) {
    constexpr uint32_t sd = 0x08221180u;  // R5C822
    constexpr uint32_t mmc = 0x08431180u; // R5C843
    if (!g_hal->pci_write8 ||
        g_hal->pci_read32(bus, slot, 1, abi::kPciRegVendorId) != sd ||
        g_hal->pci_read32(bus, slot, 2, abi::kPciRegVendorId) != mmc) return;

    constexpr uint8_t write_enable = 0xca, function_disable = 0xcb;
    constexpr uint8_t disable_mmc = 1u << 1;
    const uint32_t config = g_hal->pci_read32(bus, slot, 0, 0xc8);
    const uint8_t disabled = static_cast<uint8_t>(config >> 24);
    if (disabled & disable_mmc) return;
    g_hal->pci_write8(bus, slot, 0, write_enable, 0x57);
    g_hal->pci_write8(bus, slot, 0, function_disable, disabled | disable_mmc);
    g_hal->pci_write8(bus, slot, 0, write_enable, static_cast<uint8_t>(config >> 16));
}

void enumerate_pci_bus_num(uint8_t bus, int32_t parent, int only = -1, const kern::pci::Bar* hot_bars = nullptr) {
    if (!g_hal || !g_hal->pci_read32) return;
    for (uint8_t slot = 0; slot < 32; ++slot) {
        if (only >= 0 && slot != only) continue;
        if (g_hal->pci_addr_valid && !g_hal->pci_addr_valid(bus, slot)) continue;
        const uint32_t id0 = g_hal->pci_read32(bus, slot, 0, abi::kPciRegVendorId);
        const uint16_t v0 = static_cast<uint16_t>(id0 & 0xFFFFu);
        if (v0 == 0xFFFFu || v0 == 0x0000u) continue;
        const uint8_t hdr0 = static_cast<uint8_t>((g_hal->pci_read32(bus, slot, 0, abi::kPciRegHeaderType) >> 16) & 0xFFu);
        const uint8_t max_func = ((hdr0 & 0x80u) != 0) ? 8u : 1u;
        if (only < 0 && max_func > 1 && v0 == abi::kPciVendRicoh && (id0 >> 16) == abi::kPciDevRicohR5c832)
            ricoh_route_sd(bus, slot);
        for (uint8_t func = 0; func < max_func; ++func) {
            const uint32_t id = (func == 0) ? id0 : g_hal->pci_read32(bus, slot, func, abi::kPciRegVendorId);
            const uint16_t vend = static_cast<uint16_t>(id & 0xFFFFu);
            if (vend == 0xFFFFu || vend == 0x0000u) continue;
            const uint32_t cmd_sts = g_hal->pci_read32(bus, slot, func, abi::kPciRegCommand);
            const uint32_t cls_reg = g_hal->pci_read32(bus, slot, func, abi::kPciRegClassRev);
            const uint8_t hdr_type = static_cast<uint8_t>(
                (g_hal->pci_read32(bus, slot, func, abi::kPciRegHeaderType) >> 16) & 0x7Fu);
            const uint32_t irq_reg = g_hal->pci_read32(bus, slot, func, abi::kPciRegIrq);
            const uint32_t subsys = (hdr_type == 0)
                ? g_hal->pci_read32(bus, slot, func, abi::kPciRegSubsys) : 0u;
            const uint8_t caps_ptr = (((cmd_sts >> 16) & abi::kPciStsCapList) != 0)
                ? static_cast<uint8_t>(g_hal->pci_read32(bus, slot, func, abi::kPciRegCapPtr) & 0xFCu) : 0u;

            PciDevice* dp = g_pci_devs.push_back(PciDevice{});
            if (!dp) {
                kwrite("[kern] pci: out of memory for the device table\n");
                return;
            }
            const int32_t self = static_cast<int32_t>(g_pci_devs.size() - 1u);
            PciDevice& d = *dp;
            d.bus           = bus;
            d.slot          = slot;
            d.func          = func;
            d.parent        = parent;
            const uint8_t legacy_irq = static_cast<uint8_t>(irq_reg & 0xFFu);
            const uint8_t int_pin    = static_cast<uint8_t>((irq_reg >> 8) & 0xFFu);
            uint32_t routed_irq = legacy_irq;
            if (g_hal->pci_route_irq) {
                routed_irq = g_hal->pci_route_irq(bus, slot, func, int_pin, legacy_irq);
            }
            if (legacy_irq == 0xFFu && routed_irq == legacy_irq) routed_irq = 0; // not connected
            d.irq           = routed_irq;
            d.intx_irq      = d.irq;
            d.vendor        = vend;
            d.device        = static_cast<uint16_t>((id >> 16) & 0xFFFFu);
            d.subsys_vendor = static_cast<uint16_t>(subsys & 0xFFFFu);
            d.subsys_device = static_cast<uint16_t>((subsys >> 16) & 0xFFFFu);
            d.cmd           = static_cast<uint16_t>(cmd_sts & 0xFFFFu);
            d.cls           = static_cast<uint8_t>((cls_reg >> 24) & 0xFFu);
            d.sub           = static_cast<uint8_t>((cls_reg >> 16) & 0xFFu);
            d.prog_if       = static_cast<uint8_t>((cls_reg >> 8) & 0xFFu);
            d.rev           = static_cast<uint8_t>(cls_reg & 0xFFu);
            d.caps_ptr      = caps_ptr;
            d.hdr_type      = hdr_type;
            if (only < 0) {
                kern::pci::probe_bars(*g_hal, kern::pci::Bdf{bus, slot, func}, hdr_type, d.bars);
            } else if (hot_bars) {
                for (size_t n = 0; n < abi::kPciNumBars; ++n) d.bars[n] = hot_bars[n];
            }
            d.owner_pid     = 0;
            d.dma_pid       = 0;
            d.dma_keep      = 0;
            d.msi_cap       = 0;
            d.msix_cap      = 0;
            d.msi_enabled   = 0;
            d.pm_cap        = 0;
            d.pm_state      = 0;
            d.pm_saved_valid = false;
            d.removed       = false;
            d.virtio        = abi::VirtioPciCaps{};
            d.driver[0]     = '\0';

            // Parse PCI capability list (PM 0x01, MSI 0x05, MSI-X 0x11, and VirtIO-PCI Modern 0x09).
            if (caps_ptr != 0) {
                abi::VirtioPciCaps virtio[abi::kPciNumBars]{};
                uint32_t types[abi::kPciNumBars]{}, all_types = 0;
                uint8_t cp = caps_ptr;
                for (int hops = 0; hops < 24 && cp >= 0x40u; ++hops) {
                    const uint32_t w0 = g_hal->pci_read32(bus, slot, func, cp);
                    const uint8_t cap_id = static_cast<uint8_t>(w0 & 0xFFu);
                    const uint8_t next   = static_cast<uint8_t>((w0 >> 8) & 0xFCu);
                    const uint8_t cfg_ty = static_cast<uint8_t>((w0 >> 24) & 0xFFu);
                    if (cap_id == abi::kPciCapIdPm && d.pm_cap == 0) {
                        d.pm_cap = cp;
                        d.pm_state = static_cast<uint8_t>(
                            g_hal->pci_read32(bus, slot, func, static_cast<uint8_t>(cp + 4u)) & 0x3u);
                    } else if (cap_id == abi::kPciCapIdExp) {
                        d.pcie_cap = cp;
                    } else if (cap_id == abi::kPciCapIdMsi) {
                        d.msi_cap = cp;
                    } else if (cap_id == abi::kPciCapIdMsix) {
                        d.msix_cap = cp;
                    } else if (vend == abi::kPciVendVirtio && cap_id == abi::kPciCapIdVendor) {
                        const uint32_t w1 = g_hal->pci_read32(bus, slot, func, static_cast<uint8_t>(cp + 4));
                        const uint8_t bar = static_cast<uint8_t>(w1 & 0xFFu);
                        const uint32_t off = g_hal->pci_read32(bus, slot, func, static_cast<uint8_t>(cp + 8));
                        if (bar < abi::kPciNumBars && cfg_ty >= abi::kVirtioPciCapCommonCfg && cfg_ty <= abi::kVirtioPciCapDeviceCfg) {
                            abi::VirtioPciCaps& v = virtio[bar];
                            types[bar] |= 1u << cfg_ty, all_types |= 1u << cfg_ty;
                            v.bar_idx = bar, v.valid = 1;
                            if (cfg_ty == abi::kVirtioPciCapCommonCfg) v.common_off = off;
                            else if (cfg_ty == abi::kVirtioPciCapIsrCfg) v.isr_off = off;
                            else if (cfg_ty == abi::kVirtioPciCapDeviceCfg) v.dev_off = off;
                            else v.notify_off = off, v.notify_mult = g_hal->pci_read32(bus, slot, func, static_cast<uint8_t>(cp + 16));
                        }
                    }
                    if (next == 0 || next == cp) break;
                    cp = next;
                }
                // The drivers map one BAR with all of them, or use the legacy registers.
                for (size_t b = abi::kPciNumBars; b-- > 0;)
                    if (types[b] == all_types && types[b] & 1u << abi::kVirtioPciCapCommonCfg) d.virtio = virtio[b];
            }
            if (only >= 0) d.irq = 0; // Wait for D0 and BAR restoration at mapping time.

            if (d.pcie_cap != 0) {
                d.rebar_cap = kern::pci::find_ext_cap(*g_hal, kern::pci::Bdf{bus, slot, func}, abi::kPciExtCapIdRebar);
            }

            // Recurse into PCI-to-PCI / PCIe Root Port bridges (Header Type 1, class 06:04).
            if (only < 0 && hdr_type == 1 && d.cls == 0x06u && d.sub == 0x04u) {
                const uint8_t sec_bus = static_cast<uint8_t>((g_hal->pci_read32(bus, slot, func, abi::kPciRegBridgeBus) >> 8) & 0xFFu);
                if (sec_bus > bus) {
                    enumerate_pci_bus_num(sec_bus, self);
                }
            }
        }
    }
}

struct RebarCtx {
    size_t dev;
};

// Busy if the range overlaps another BAR or the window of a bridge that is not an ancestor.
bool pci_range_busy(void* ctx, uint32_t bar, uint64_t base, uint64_t size) {
    const size_t self = static_cast<RebarCtx*>(ctx)->dev;
    const uint64_t last = base + size - 1u;
    const kern::pci::Bar& own = g_pci_devs[self].bars[bar];
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        const PciDevice& o = g_pci_devs[i];
        for (uint32_t b = 0; b < abi::kPciNumBars; ++b) {
            const kern::pci::Bar& ob = o.bars[b];
            if ((i == self && b == bar) || (ob.flags & abi::kPciBarIo) || ob.size == 0 || ob.addr == 0) continue;
            if (ob.addr <= last && base <= ob.addr + ob.size - 1u) return true;
        }
        if (o.hdr_type != 1 || !g_hal->pci_read32) continue;
        const kern::pci::Bdf bf{o.bus, o.slot, o.func};
        const kern::pci::Range wins[2] = {kern::pci::bridge_mem_window(*g_hal, bf), kern::pci::bridge_pref_window(*g_hal, bf)};
        for (const kern::pci::Range& w : wins) {
            if (w.base > w.limit || w.contains(own.addr, own.size)) continue;
            if (w.base <= last && base <= w.limit) return true;
        }
    }
    return false;
}

void fmt_size(kern::String& out, uint64_t bytes) {
    static constexpr char kUnit[] = "\0KMGTP";
    uint32_t u = 0;
    while (u + 2u < sizeof(kUnit) && bytes >= 1024u && (bytes & 1023u) == 0) {
        bytes >>= 10;
        ++u;
    }
    out.fmt("%llu", static_cast<unsigned long long>(bytes));
    if (u) out.push_back(kUnit[u]);
}

// Grow PCIe Resizable BARs within the already-assigned upstream bridge window (no window reallocation).
// Links of occupied ports: one below the maximum of both ends explains slow devices
void pci_log_links() {
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        const PciDevice& d = g_pci_devs[i];
        kern::pci::Link l;
        if (!kern::pci::port_link(*g_hal, kern::pci::Bdf{d.bus, d.slot, d.func}, d.pcie_cap, l)) continue;
        kwrite("[kern] pci %02x:%02x.%u link %s GT/s x%u, port maximum %s GT/s x%u\n", d.bus, d.slot, d.func,
               kern::pci::link_speed_name(l.speed), l.width, kern::pci::link_speed_name(l.max_speed), l.max_width);
    }
}

void pci_resize_bars() {
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        PciDevice& d = g_pci_devs[i];
        if (d.rebar_cap == 0) continue;
        kern::pci::Range wins[2]{};
        uint32_t nwin = 0;
        if (d.parent >= 0) {
            const PciDevice& up = g_pci_devs[static_cast<size_t>(d.parent)];
            const kern::pci::Bdf ub{up.bus, up.slot, up.func};
            wins[nwin++] = kern::pci::bridge_pref_window(*g_hal, ub);
            wins[nwin++] = kern::pci::bridge_mem_window(*g_hal, ub);
        }
        RebarCtx ctx{i};
        kern::pci::RebarResult res[abi::kPciNumBars];
        const uint32_t n = kern::pci::rebar_grow(*g_hal, kern::pci::Bdf{d.bus, d.slot, d.func}, d.rebar_cap, d.bars,
                                                 wins, nwin, pci_range_busy, &ctx, res, abi::kPciNumBars);
        static const char* const kWhat[] = {"resized", "at maximum", "kept: no free space in bridge window",
                                            "kept: no upstream bridge window", "kept: resize failed"};
        for (uint32_t k = 0; k < n; ++k) {
            const kern::pci::RebarResult& r = res[k];
            kern::String out;
            out.fmt("[kern] pci %02x:%02x.%u rebar bar%u ", d.bus, d.slot, d.func, r.bar);
            fmt_size(out, r.old_size);
            if (r.status == kern::pci::RebarResult::kResized) {
                out += " -> ";
                fmt_size(out, r.new_size);
                out.fmt(" @0x%llx", static_cast<unsigned long long>(r.new_addr));
            }
            out += " max=";
            fmt_size(out, r.max_size);
            out.fmt(" %s\n", kWhat[r.status]);
            kwrite_buf(out.data(), out.size());
        }
    }
}

// Command register decode enables for the BAR types a function implements.
uint32_t pci_decode_bits(const PciDevice& d) {
    uint32_t bits = 0;
    for (const kern::pci::Bar& b : d.bars) {
        if (b.size == 0) continue;
        bits |= (b.flags & abi::kPciBarIo) ? abi::kPciCmdIoSpace : abi::kPciCmdMemSpace;
    }
    return bits;
}

// The bus master bit of a bridge lets the devices below it reach memory.
bool pci_is_bridge(const PciDevice& d) { return d.cls == abi::kPciClassBridge; }

// The memory of a released device goes back to the system, so it must not master the bus any more.
void pci_stop_dma(PciDevice& d) {
    d.dma_on = false;
    if (pci_is_bridge(d) || !g_hal || !g_hal->pci_read32 || !g_hal->pci_write32) return;
    const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu;
    if (!(cmd & abi::kPciCmdBusMaster)) return;
    d.cmd = static_cast<uint16_t>(cmd & ~abi::kPciCmdBusMaster);
    g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, d.cmd);
}

#if defined(__i386__) || defined(__x86_64__) || defined(__aarch64__)
// The new PMM cannot honour a previous driver's retained DMA allocations.
// Check under the kernel lock after init has stopped the device servers.
// The HAL fences bus masters left by firmware before replacing the image.
bool kexec_dma_ready() {
    for (const PciDevice& d : g_pci_devs) {
        if (pci_is_bridge(d)) continue;
        // Mapping registers also records dma_pid for PIO-only users such as SMBus.
        const bool display = d.cls == abi::kPciClassDisplay && (d.owner_pid || d.dma_pid);
        const bool mastering = d.dma_pid && pci_responds(d) &&
            (g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & abi::kPciCmdBusMaster);
        if (!d.dma_keep && !d.dma_on && !display && !mastering) continue;
        kwrite("[kern] kexec: PCI %02x:%02x.%u still owns DMA or display resources\n",
               d.bus, d.slot, d.func);
        return false;
    }
    return true;
}
#endif

// A device may still run as its last driver or the firmware left it: DMA waits until the new driver has reset it and asks.
// Displays keep showing a picture from memory.
// USB controllers keep what they have: the firmware may serve its keyboard until the driver takes over.
uint32_t pci_command_for_driver(const PciDevice& d, uint32_t cmd) {
    const bool usb = d.cls == abi::kPciClassSerial && d.sub == 0x03u;
    if (d.cls == abi::kPciClassDisplay) cmd |= abi::kPciCmdBusMaster;
    else if (!d.dma_on && !usb && !pci_is_bridge(d)) cmd &= ~uint32_t{abi::kPciCmdBusMaster};
    return cmd | pci_decode_bits(d);
}

int32_t pci_start_dma(PciDevice& d) {
    d.dma_on = true;
    if (!g_hal->pci_read32 || !g_hal->pci_write32) return abi::kErrOk;
    const uint32_t cmd = (g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu) | abi::kPciCmdBusMaster;
    g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, cmd);
    d.cmd = static_cast<uint16_t>(cmd);
    return abi::kErrOk;
}

// DMA and register accesses pass every bridge above the device; firmware may leave some of them disabled.
void pci_enable_bridges(const PciDevice& d) {
    constexpr uint32_t kNeed = abi::kPciCmdMemSpace | abi::kPciCmdBusMaster;
    for (int32_t p = d.parent; p >= 0; p = g_pci_devs[static_cast<size_t>(p)].parent) {
        PciDevice& up = g_pci_devs[static_cast<size_t>(p)];
        const uint32_t cmd = g_hal->pci_read32(up.bus, up.slot, up.func, abi::kPciRegCommand) & 0xFFFFu;
        if ((cmd & kNeed) == kNeed) continue;
        up.cmd = static_cast<uint16_t>(cmd | kNeed);
        g_hal->pci_write32(up.bus, up.slot, up.func, abi::kPciRegCommand, up.cmd);
        kwrite("[kern] pci %02x:%02x.%u bridge enabled, command 0x%04x -> 0x%04x\n", up.bus, up.slot, up.func, cmd,
               static_cast<uint32_t>(up.cmd));
    }
}

// Memory windows a bridge forwards downstream; BARs outside of them are unreachable.
void pci_log_bridge(const PciDevice& d) {
    const kern::pci::Bdf f{d.bus, d.slot, d.func};
    const uint32_t buses = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegBridgeBus);
    const kern::pci::Range wins[2] = {kern::pci::bridge_mem_window(*g_hal, f), kern::pci::bridge_pref_window(*g_hal, f)};
    static const char* const kName[2] = {" mem=", " pref="};
    kern::String out;
    out.fmt("[kern] pci %02x:%02x.%u bridge bus=%02x-%02x", d.bus, d.slot, d.func, (buses >> 8) & 0xFFu, (buses >> 16) & 0xFFu);
    for (uint32_t i = 0; i < 2; ++i) {
        out += kName[i];
        if (wins[i].base > wins[i].limit) out += "none";
        else out.fmt("0x%llx-0x%llx", static_cast<unsigned long long>(wins[i].base),
                     static_cast<unsigned long long>(wins[i].limit));
    }
    out += "\n";
    kwrite_buf(out.data(), out.size());
}

void pci_log_write(void*, const kern::pci::CfgChange& c) {
    kern::String out;
    out.fmt("[kern] pci write %02x:%02x.%u +0x%02x 0x%08x -> 0x%08x", c.f.bus, c.f.slot, c.f.func, c.reg, c.old_val, c.val);
    if (c.ok) out += " ok\n";
    else out.fmt(" FAILED, reads 0x%08x\n", c.readback);
    kwrite_buf(out.data(), out.size());
}

void pci_log_assign(void*, const kern::pci::AssignResult& r) {
    const PciDevice& d = g_pci_devs[r.node];
    kern::String out;
    out.fmt("[kern] pci %02x:%02x.%u bar%u ", d.bus, d.slot, d.func, r.bar);
    fmt_size(out, d.bars[r.bar].size);
    if (r.status == kern::pci::AssignResult::kAssigned) out.fmt(" assigned 0x%llx\n", static_cast<unsigned long long>(r.addr));
    else out += r.status == kern::pci::AssignResult::kNoSpace ? " not assigned: no free space on the bridge path\n"
                                                              : " not assigned: register write failed, rolled back\n";
    kwrite_buf(out.data(), out.size());
}

// Preserve the legacy BAR0 enable step so devmgr can discover the newly assigned device.
void pci_finish_fallback(void* ctx, const kern::pci::AssignResult& r) {
    if (r.status == kern::pci::AssignResult::kAssigned) {
        PciDevice& d = g_pci_devs[r.node];
        const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu;
        g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, cmd | abi::kPciCmdMemSpace);
        d.cmd = static_cast<uint16_t>(g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand));
    }
    pci_log_assign(ctx, r);
}

// Assign memory BARs the firmware left at 0 inside the ranges the host bridge routes to PCI.
void pci_assign_bars() {
    kern::Vec<kern::pci::Range> host, reserved;
    kern::Vec<kern::pci::Node> nodes;
    hal::PciHostWindow w{};
    bool ok = true;
    bool fallback = true;
    for (uint32_t i = 0; g_hal->pci_host_window && g_hal->pci_host_window(i, &w); ++i) {
        fallback = false;
        if (w.enabled && w.base <= w.limit) ok = host.push_back({w.base, w.limit}) && ok;
    }
    // With no host description, search the legacy aperture only after all BARs and windows are known.
    if (fallback) ok = host.push_back({0xE0000000ull, 0xEFFFFFFFull});
    uint64_t base = 0, limit = 0;
    for (uint32_t i = 0; !host.empty() && g_hal->pci_host_reserved && g_hal->pci_host_reserved(i, &base, &limit); ++i) {
        for (const kern::pci::Range& h : host) {
            if (base <= limit && base <= h.limit && h.base <= limit) {
                ok = reserved.push_back({base, limit}) && ok;
                kwrite("[kern] pci host reserved 0x%llx-0x%llx\n", static_cast<unsigned long long>(base),
                       static_cast<unsigned long long>(limit));
                break;
            }
        }
    }
    for (PciDevice& d : g_pci_devs) ok = nodes.push_back({{d.bus, d.slot, d.func}, d.parent, d.hdr_type, d.bars}) && ok;
    if (ok) {
        kern::pci::assign_unset_bars(*g_hal, {nodes.begin(), nodes.size(), host.begin(), host.size(), reserved.begin(),
                                              reserved.size(), pci_log_write, fallback ? pci_finish_fallback : pci_log_assign,
                                              nullptr, fallback});
    } else {
        kwrite("[kern] pci: out of memory, unassigned BARs left alone\n");
    }
    host.release();
    reserved.release();
    nodes.release();
}

void pci_log_host() {
    hal::PciHostInfo hi{};
    if (g_hal->pci_host_info && g_hal->pci_host_info(&hi)) {
        kwrite("[kern] pci host: cpu family=0x%x model=0x%x phys_bits=%u ram_top=0x%llx,0x%llx\n", hi.cpu_family, hi.cpu_model,
               hi.phys_bits, static_cast<unsigned long long>(hi.ram_top_low), static_cast<unsigned long long>(hi.ram_top_high));
    }
    hal::PciHostWindow w{};
    for (uint32_t i = 0; g_hal->pci_host_window && g_hal->pci_host_window(i, &w); ++i) {
        kwrite("[kern] pci host window%u 0x%llx-0x%llx %s raw=%08x,%08x,%08x\n", i, static_cast<unsigned long long>(w.base),
               static_cast<unsigned long long>(w.limit), w.enabled ? "enabled" : "free", w.raw[0], w.raw[1], w.raw[2]);
    }
}

void pci_log_devices() {
    for (const PciDevice& d : g_pci_devs) {
        if (d.hdr_type == 1) pci_log_bridge(d);
        if (pci_decode_bits(d) == 0) continue;
        kern::String out;
        out.fmt("[kern] pci %02x:%02x.%u %04x:%04x", d.bus, d.slot, d.func, d.vendor, d.device);
        for (uint32_t b = 0; b < abi::kPciNumBars; ++b) {
            const kern::pci::Bar& bar = d.bars[b];
            if (bar.size == 0) continue;
            out.fmt(" bar%u=0x%llx/", b, static_cast<unsigned long long>(bar.addr));
            fmt_size(out, bar.size);
            out += (bar.flags & abi::kPciBarIo) ? ",io" : ((bar.flags & abi::kPciBarMem64) ? ",mem64" : ",mem32");
            if (bar.flags & abi::kPciBarPrefetch) out += ",pref";
            if (bar.addr == 0) out += ",unassigned";
        }
        if (d.pcie_cap) out += " pcie";
        if (d.rebar_cap) out.fmt(" rebar@0x%x", d.rebar_cap);
        out += "\n";
        kwrite_buf(out.data(), out.size());
    }
}

static int32_t pci_index(kern::pci::Bdf f) {
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        const PciDevice& d = g_pci_devs[i];
        if (!d.removed && d.bus == f.bus && d.slot == f.slot && d.func == f.func) return static_cast<int32_t>(i);
    }
    return -1;
}

static bool pci_bar_overlaps_any(uint64_t addr, uint64_t size) {
    for (const auto& d : g_pci_devs) {
        if (d.removed) continue;
        for (const auto& b : d.bars) {
            if (b.addr && b.size && !(b.flags & abi::kPciBarIo) &&
                b.addr < addr + size && addr < b.addr + b.size) {
                return true;
            }
        }
    }
    return false;
}

static uint64_t pci_alloc_in_window(const kern::pci::Range& win, uint64_t size, bool is64) {
    if (win.base > win.limit || size == 0) return 0;
    const uint64_t align = size < 4096u ? 4096u : size;
    uint64_t cand = (win.base + align - 1u) & ~(align - 1u);
    const uint64_t max_lim = is64 ? win.limit : (win.limit < 0xFFFFFFFFULL ? win.limit : 0xFFFFFFFFULL);
    while (cand >= win.base && cand + size - 1u >= cand && cand + size - 1u <= max_lim) {
        if (!pci_bar_overlaps_any(cand, size)) return cand;
        cand += align;
    }
    return 0;
}

static void pci_teardown_device(PciDevice& d) {
    if (d.removed) return;
    pci_stop_dma(d);
    if (g_hal && g_hal->iommu_detach_device) {
        const uint16_t bdf = static_cast<uint16_t>((static_cast<uint16_t>(d.bus) << 8) |
                                                   (static_cast<uint16_t>(d.slot) << 3) | d.func);
        (void)g_hal->iommu_detach_device(bdf);
    }
    if (d.owner_pid != 0) {
        pci_io_bars(d, d.owner_pid, false);
        agp_gart_unbound(d);
    }
    if (d.msi_enabled && g_hal && g_hal->msi_free) {
        if (d.irq < g_irq_lines.size()) {
            IrqLine& line = g_irq_lines[d.irq];
            line.msi = kMsiNone;
            line.msi_masked = false;
            line.msi_reg = 0;
            line.msix_ctrl = nullptr;
        }
        g_hal->msi_free(d.irq);
        d.msi_enabled = 0;
    }
    d.owner_pid = 0;
    d.dma_pid = 0;
    d.driver[0] = '\0';
    d.removed = true;
}

int32_t pci_remove_device(uint8_t bus, uint8_t slot, uint8_t func) {
    const int32_t idx = pci_index(kern::pci::Bdf{bus, slot, func});
    if (idx < 0) return abi::kErrNoEnt;
    // Remove downstream children first if this is a PCIe bridge/switch.
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        if (!g_pci_devs[i].removed && g_pci_devs[i].parent == idx) {
            (void)pci_remove_device(g_pci_devs[i].bus, g_pci_devs[i].slot, g_pci_devs[i].func);
        }
    }
    PciDevice& d = g_pci_devs[idx];
    pci_teardown_device(d);
    kwrite("[kern] pcie hotplug: removed %02x:%02x.%u (%04x:%04x)\n",
           d.bus, d.slot, d.func, d.vendor, d.device);
    return abi::kErrOk;
}

static void pci_enable_hotplug_slots() {
    if (!g_hal->pci_read32 || !g_hal->pci_write32) return;
    for (const PciDevice& d : g_pci_devs) {
        if (d.removed || d.hdr_type != 1 || !d.pcie_cap || d.cls != 6 || d.sub != 4) continue;
        const uint32_t cap = g_hal->pci_read32(d.bus, d.slot, d.func, d.pcie_cap);
        const uint32_t port_type = (cap >> 20) & 0xFu;
        if ((port_type != 4u && port_type != 6u) || (cap & (1u << 24)) == 0u) continue;
        const uint32_t sltcap = g_hal->pci_read32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.pcie_cap + 0x14u));
        if ((sltcap & (1u << 6)) == 0u) continue; // Hot-Plug Capable
        // Enable Presence Detect Changed + Data Link Layer State Changed + Command Completed events, clear W1C status.
        const uint32_t sltctl_sts = g_hal->pci_read32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.pcie_cap + 0x18u));
        const uint32_t ctl = (sltctl_sts & 0xFFFFu) | (1u << 3) | (1u << 12); // PDCE | DLLSCE
        const uint32_t sts_clear = (0x01FFu << 16);
        g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.pcie_cap + 0x18u), ctl | sts_clear);
    }
}

// Generic PCIe / NVMe / Thunderbolt native hotplug rescan (called under g_kern_lock).
// Scans all PCIe bridges/hotplug ports for newly inserted or surprise-removed functions,
// assigns BARs within parent bridge windows, configures MSI/MSI-X, and cleans up removed devices.
int32_t pci_rescan_hotplug() {
    if constexpr (!kHasPci) return abi::kErrNotImpl;
    if (!g_hal->pci_read32 || !g_hal->pci_write32) return abi::kErrNotImpl;
    int32_t changes = 0;

    // 1. Surprise-removal detection on previously enumerated downstream devices.
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        PciDevice& d = g_pci_devs[i];
        if (d.removed || d.parent < 0) continue;
        if (!pci_responds(d)) {
            (void)pci_remove_device(d.bus, d.slot, d.func);
            ++changes;
        }
    }

    // 2. Scan downstream buses of all active PCI-to-PCI / PCIe bridges & Thunderbolt switches.
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        const PciDevice br = g_pci_devs[i];
        if (br.removed || br.hdr_type != 1 || br.cls != 6 || br.sub != 4) continue;
        if (!pci_responds(br)) continue;

        // Acknowledge any pending PCIe Slot Status W1C hotplug events (PDC/ABP/DLLSC).
        if (br.pcie_cap != 0) {
            const uint32_t cap = g_hal->pci_read32(br.bus, br.slot, br.func, br.pcie_cap);
            if ((cap & (1u << 24)) != 0u) {
                const uint32_t slt = g_hal->pci_read32(br.bus, br.slot, br.func, static_cast<uint8_t>(br.pcie_cap + 0x18u));
                const uint16_t sts = static_cast<uint16_t>(slt >> 16);
                if (sts & 0x011Fu) {
                    g_hal->pci_write32(br.bus, br.slot, br.func, static_cast<uint8_t>(br.pcie_cap + 0x18u),
                                       (slt & 0xFFFFu) | (static_cast<uint32_t>(sts & 0x011Fu) << 16));
                }
            }
        }

        const uint32_t bus_reg = g_hal->pci_read32(br.bus, br.slot, br.func, abi::kPciRegBridgeBus);
        const uint8_t sec_bus = static_cast<uint8_t>((bus_reg >> 8) & 0xFFu);
        if (sec_bus == 0 || sec_bus == br.bus) continue;

        const kern::pci::Bdf br_bdf{br.bus, br.slot, br.func};
        const kern::pci::Range mem_win = kern::pci::bridge_mem_window(*g_hal, br_bdf);
        const kern::pci::Range pref_win = kern::pci::bridge_pref_window(*g_hal, br_bdf);

        for (uint8_t slot = 0; slot < 32u; ++slot) {
            const uint32_t id0 = g_hal->pci_read32(sec_bus, slot, 0, 0);
            if ((id0 & 0xFFFFu) == 0xFFFFu || (id0 & 0xFFFFu) == 0u) continue;
            const uint8_t hdr0 = static_cast<uint8_t>((g_hal->pci_read32(sec_bus, slot, 0, abi::kPciRegHeaderType) >> 16) & 0xFFu);
            const uint8_t max_func = (hdr0 & 0x80u) ? 8u : 1u;

            for (uint8_t func = 0; func < max_func; ++func) {
                const kern::pci::Bdf f{sec_bus, slot, func};
                if (pci_index(f) >= 0) continue;
                const uint32_t id = g_hal->pci_read32(sec_bus, slot, func, 0);
                if ((id & 0xFFFFu) == 0xFFFFu || (id & 0xFFFFu) == 0u) continue;
                const uint8_t htype = static_cast<uint8_t>((g_hal->pci_read32(sec_bus, slot, func, abi::kPciRegHeaderType) >> 16) & 0x7Fu);

                kern::pci::Bar bars[abi::kPciNumBars]{};
                kern::pci::probe_bars(*g_hal, f, htype, bars);
                bool enable_mem = false;
                const uint32_t nbars = (htype == 1u) ? 2u : abi::kPciNumBars;
                for (uint32_t b = 0; b < nbars; ++b) {
                    if (bars[b].size == 0 || (bars[b].flags & abi::kPciBarIo)) continue;
                    if (bars[b].addr == 0) {
                        const bool is64 = (bars[b].flags & abi::kPciBarMem64) != 0;
                        const bool pref = (bars[b].flags & abi::kPciBarPrefetch) != 0;
                        uint64_t addr = pref ? pci_alloc_in_window(pref_win, bars[b].size, is64) : 0;
                        if (!addr) addr = pci_alloc_in_window(mem_win, bars[b].size, is64);
                        if (addr != 0) {
                            const uint16_t reg = static_cast<uint16_t>(abi::kPciRegBar0 + b * 4u);
                            g_hal->pci_write32(sec_bus, slot, func, reg, static_cast<uint32_t>(addr));
                            if (is64 && b + 1u < nbars) {
                                g_hal->pci_write32(sec_bus, slot, func, static_cast<uint16_t>(reg + 4u),
                                                   static_cast<uint32_t>(addr >> 32));
                            }
                            bars[b].addr = addr;
                        }
                    }
                    if (bars[b].addr != 0) enable_mem = true;
                }
                if (enable_mem) {
                    const uint32_t cmd = g_hal->pci_read32(sec_bus, slot, func, abi::kPciRegCommand) & 0xFFFFu;
                    g_hal->pci_write32(sec_bus, slot, func, abi::kPciRegCommand, cmd | abi::kPciCmdMemSpace);
                }

                const size_t before = g_pci_devs.size();
                enumerate_pci_bus_num(sec_bus, static_cast<int32_t>(i), slot, bars);
                for (size_t k = before; k < g_pci_devs.size(); ++k) {
                    (void)pci_configure_msi(g_pci_devs[k]);
                    kwrite("[kern] pcie hotplug: added %02x:%02x.%u (%04x:%04x cls=%02x:%02x)\n",
                           g_pci_devs[k].bus, g_pci_devs[k].slot, g_pci_devs[k].func,
                           g_pci_devs[k].vendor, g_pci_devs[k].device, g_pci_devs[k].cls, g_pci_devs[k].sub);
                    ++changes;
                }
                break; // enumerate_pci_bus_num(..., slot, ...) scans all functions of `slot`
            }
        }
    }

    return changes;
}

// Called under the kernel lock. Append only, keeping existing device indices,
// IRQs, mappings and parent chains intact. Never probe BARs on owned devices.
int32_t pci_scan_usb() {
    if constexpr (!kHasPci) return abi::kErrNotImpl;
    if (!g_hal->pci_read32 || !g_hal->pci_write32) return abi::kErrNotImpl;
    bool watch = false;
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        const PciDevice& root = g_pci_devs[i];
        if (root.bus || root.hdr_type != 1 || !root.pcie_cap || root.cls != 6 || root.sub != 4) continue;
        const kern::pci::Bdf port{0, root.slot, root.func};
        const uint32_t cap = g_hal->pci_read32(0, root.slot, root.func, root.pcie_cap);
        if (((cap >> 20) & 15u) != 4u) continue;
        // Some firmware hides the hotplug capability on the internal Thunderbolt port.
        const bool alpine = root.vendor == 0x8086 && root.device == 0x9d10;
        if (!alpine && (!(cap & (1u << 24)) ||
            !(g_hal->pci_read32(0, root.slot, root.func, root.pcie_cap + 0x14u) & (1u << 6)))) continue;
        watch = true;
        kern::pci::UsbRoute path{};
        if (!kern::pci::usb_route(*g_hal, port, path)) continue;
        const auto f = path.controller;
        const int32_t known = pci_index(f);
        const uint32_t id = g_hal->pci_read32(f.bus, 0, 0, 0);
        if (!(id & 0xffffu) || (id & 0xffffu) == 0xffffu) continue;
        if (known >= 0) {
            const PciDevice& d = g_pci_devs[known];
            const uint32_t addr = g_hal->pci_read32(f.bus, 0, 0, abi::kPciRegBar0) & ~15u;
            if ((addr && addr != d.bars[0].addr) || d.owner_pid || d.dma_pid || d.dma_keep || d.vendor != (id & 0xffffu) || d.device != id >> 16 ||
                !path.mem.contains(d.bars[0].addr, d.bars[0].size)) continue;
        } else {
            if (!g_pci_devs.reserve(g_pci_devs.size() + 3u)) return abi::kErrNoMem;
            int32_t parent = static_cast<int32_t>(i);
            if (path.switched) {
                for (auto bridge : path.bridges) {
                    if (pci_index(bridge) < 0) enumerate_pci_bus_num(bridge.bus, parent, bridge.slot);
                    const int32_t index = pci_index(bridge);
                    if (index < 0 || g_pci_devs[index].parent != parent) return 0;
                    parent = index;
                }
            }
            kern::pci::Bar bars[abi::kPciNumBars]{};
            kern::pci::probe_bars(*g_hal, f, 0, bars);
            auto& bar = bars[0];
            if (!bar.size || (bar.flags & abi::kPciBarIo)) continue;
            // The hotplug path supports single-aperture controllers only.
            bool extra = false;
            for (size_t n = 1; n < abi::kPciNumBars; ++n) extra |= bars[n].size != 0;
            if (extra) continue;
            const uint64_t addr = bar.addr ? bar.addr : path.mem.base;
            if ((addr & (bar.size - 1u)) || !path.mem.contains(addr, bar.size)) continue;
            bool busy = false;
            for (const auto& d : g_pci_devs) {
                for (const auto& b : d.bars) {
                    if (b.addr && b.size && !(b.flags & abi::kPciBarIo) && b.addr < addr + bar.size && addr < b.addr + b.size) busy = true;
                }
            }
            if (busy || g_hal->pci_read32(f.bus, 0, 0, 0) != id) continue;
            if (!bar.addr) {
                g_hal->pci_write32(f.bus, 0, 0, abi::kPciRegBar0, static_cast<uint32_t>(addr));
                if ((g_hal->pci_read32(f.bus, 0, 0, abi::kPciRegBar0) & ~15u) != addr) continue;
                bar.addr = addr;
            }
            enumerate_pci_bus_num(f.bus, parent, 0, bars);
            if (pci_index(f) < 0) continue;
            kwrite("[kern] pci hotplug: xHCI %02x:00.0 via 00:%02x.%u\n", f.bus, port.slot, port.func);
        }
        g_pci_devs[pci_index(f)].usb_hotplug = true;
        return static_cast<int32_t>(abi::pci_encode_bdf(f.bus, 0, 0) + 1u);
    }
    return watch ? 0 : abi::kErrNoEnt;
}

void enumerate_pci_bus() {
    if constexpr (!kHasPci) return;
    g_pci_devs.clear();
    enumerate_pci_bus_num(0, -1);
#if defined(__powerpc__) && !defined(__powerpc64__)
    // Apple UniNorth has separate PCI host bridges for AGP (bus 1) and GMAC/FireWire (bus 2).
    enumerate_pci_bus_num(1, -1);
    enumerate_pci_bus_num(2, -1);
#endif
    pci_log_host();
    pci_assign_bars();
    pci_resize_bars();
    // MSI-X tables can live in a BAR that was unassigned or relocated during enumeration/resize.
    for (PciDevice& d : g_pci_devs) (void)pci_configure_msi(d);
    pci_enable_hotplug_slots();
    pci_log_links();
    pci_log_devices();
}

void enumerate_device_tree() {
    g_dt_bus_devs.clear();
    g_dt_node_count = 0;

    if (!g_boot) return;

    auto copy_cstr = [](char* dst, size_t cap, const char* src, size_t max_len = ~size_t{0}) {
        size_t k = 0;
        while (k + 1u < cap && k < max_len && src && src[k] != '\0') {
            dst[k] = src[k];
            ++k;
        }
        dst[k] = '\0';
    };

    auto make_unique_name = [&](char* dst, size_t cap, uint64_t addr, const char* base, size_t base_len) {
        kern::String s;
        s.fmt("%llx.", static_cast<unsigned long long>(addr));
        s.append(base, base_len);
        const size_t prefix_len = s.size();
        for (uint32_t suffix = 0; ; ++suffix) {
            if (suffix > 0) {
                s.set_size(prefix_len);
                s.fmt(".%u", suffix);
            }
            bool dup = false;
            for (size_t i = 0; i < g_dt_bus_devs.size(); ++i) {
                if (str_eq(s.c_str(), s.size(), g_dt_bus_devs[i].name)) { dup = true; break; }
            }
            if (!dup) break;
        }
        copy_cstr(dst, cap, s.c_str(), s.size());
    };

    if (g_boot->platform_blob != 0) {
        hal::fdt::FdtView fdt;
        if (hal::fdt::FdtView::parse(g_boot->phys_map_base + static_cast<uintptr_t>(g_boot->platform_blob), fdt)) {
            fdt.walk([&](const hal::fdt::Node& n) {
                ++g_dt_node_count;
                const char* compat = n.first_compatible();
                uint64_t reg_addr = 0, reg_size = 0;
                const bool has_reg = n.get_reg_phys(0, reg_addr, reg_size);
                uint32_t irq = 0;
                const bool has_irq = n.first_irq(irq);

                // Register enabled platform devices with compatible + reg in /dev/bus/platform.
                if (n.is_okay() && compat && has_reg && reg_addr != 0 &&
                    !(n.device_type && (hal::fdt::detail::str_eq(n.device_type, "memory") ||
                                        hal::fdt::detail::str_eq(n.device_type, "cpu")))) {
                    DtBusDev d{};
                    const char* bname = (n.name && n.name[0] != '\0') ? n.name : "dev";
                    size_t blen = 0;
                    while (bname[blen] != '\0' && bname[blen] != '@') ++blen;
                    if (blen == 0) { bname = "dev"; blen = 3; }
                    make_unique_name(d.name, sizeof(d.name), reg_addr, bname, blen);
                    copy_cstr(d.compat, sizeof(d.compat), compat);
                    d.dt_node = n.offset + 1u;
                    d.reg_addr = reg_addr;
                    d.reg_size = reg_size;
                    d.irq      = has_irq ? irq : 0u;
                    (void)g_dt_bus_devs.push_back(d);
                }
            });
        }
    }

    // Merge board-static HAL platform_devices[] into the same unified table.
    for (uint32_t i = 0; i < g_boot->platform_device_count; ++i) {
        const hal::PlatformDevice& p = g_boot->platform_devices[i];
        // Functions of the firmware behind the mailbox and sound of a display are devices of their own.
        const bool shared = p.kind == abi::kPlatformBcmThermal || p.kind == abi::kPlatformBcmVc4Disp || p.kind == abi::kPlatformBcmHdmiAudio;
        bool merged = false;
        for (size_t j = 0; !shared && j < g_dt_bus_devs.size(); ++j) {
            if (g_dt_bus_devs[j].reg_addr == p.phys || (p.fdt_node && g_dt_bus_devs[j].dt_node == p.fdt_node)) {
                if (g_dt_bus_devs[j].irq == 0 && p.irq != 0) g_dt_bus_devs[j].irq = p.irq;
                merged = true;
                break;
            }
        }
        if (merged) continue;
        const char* compat = p.compat[0] != '\0' ? p.compat
                           : p.kind == abi::kPlatformSdhci       ? "sdhci"
                           : p.kind == abi::kPlatformDwc2        ? "usb-dwc2"
                           : p.kind == abi::kPlatformEhci        ? "usb-ehci"
                           : p.kind == abi::kPlatformOhci        ? "usb-ohci"
                           : p.kind == abi::kPlatformBcmGenet    ? "bcm-genet"
                           : p.kind == abi::kPlatformCadenceGem  ? "cadence-gem"
                           : p.kind == abi::kPlatformBcmPwmAudio ? "bcm-pwm-audio"
                           : p.kind == abi::kPlatformBcmAudioDma ? "bcm-audio-dma"
                           : p.kind == abi::kPlatformBcmHdmiAudio ? "bcm-hdmi-audio"
                           : p.kind == abi::kPlatformBcmSdioWifi ? "bcm-sdio-wifi"
                           : p.kind == abi::kPlatformBcmBtUart   ? "bcm-bt-uart"
                           : p.kind == abi::kPlatformBcmI2c      ? "bcm-i2c"
                           : p.kind == abi::kPlatformBcmSpi      ? "bcm-spi"
                           : p.kind == abi::kPlatformBcmThermal  ? "bcm-thermal"
                           : p.kind == abi::kPlatformBcmVc4Disp  ? "bcm-vc4-disp"
                           : p.kind == abi::kPlatformBcmV3d      ? "bcm-v3d"
                           : p.kind == abi::kPlatformBcmPm       ? "bcm-pm"
                           : p.kind == abi::kPlatformSunxiDe2    ? "sunxi-de2"
                           : p.kind == abi::kPlatformSunxiTwi    ? "sunxi-twi"
                           : p.kind == abi::kPlatformEspScsi     ? "sunw,esp"
                           : p.kind == abi::kPlatformDwMmc       ? "dw-mmc"
                           : p.kind == abi::kPlatformRkGamepad   ? "rk-gamepad"
                           : p.kind == abi::kPlatformRk817Audio  ? "rk817-audio"
                           : p.kind == abi::kPlatformRkVop       ? "rk-vop"
                           : p.kind == abi::kPlatformMaliMidgard ? "mali-midgard"
                           : p.kind == abi::kPlatformMaliBifrost ? "mali-bifrost"
                           : p.kind == abi::kPlatformMaliValhall ? "mali-valhall"
                           : p.kind == abi::kPlatformJh7110I2c ? "jh7110-i2c"
                           : p.kind == abi::kPlatformBcmSdhost ? "bcm-sdhost"
                           : p.kind == abi::kPlatformIngenicMmc ? "ingenic-mmc"
                           : p.kind == abi::kPlatformDavicomDm9000 ? "davicom-dm9000"
                           : p.kind == abi::kPlatformIngenicLcdc ? "ingenic-lcdc"
                           : p.kind == abi::kPlatformPvrSgx ? "pvr-sgx"
                           : p.kind == abi::kPlatformIngenicNand ? "ingenic-nand"
                           : p.kind == abi::kPlatformIngenicAic ? "ingenic-aic"
                           : p.kind == abi::kPlatformSgiNewport ? "sgi,newport"
                           : p.kind == abi::kPlatformSunCg6 ? "sunw,cgsix"
                           : p.kind == abi::kPlatformSunTcx ? "sunw,tcx"
                                                                 : "platform";
        const char* bname = compat;
        for (const char* q = compat; *q; ++q) {
            if (*q == ',' && q[1] != '\0') bname = q + 1;
        }
        size_t blen = 0;
        while (bname[blen] != '\0') ++blen;
        DtBusDev d{};
        make_unique_name(d.name, sizeof(d.name), p.phys, bname, blen);
        copy_cstr(d.compat, sizeof(d.compat), compat);
        d.dt_node = 0;
        d.reg_addr = p.phys;
        d.reg_size = p.size;
        d.irq      = p.irq;
        (void)g_dt_bus_devs.push_back(d);
    }
}

bool full_port_io(const Task* t) {
    return (t->caps & (kCapConsole | kCapBlk | kCapNet | abi::kCapSuper)) != 0;
}

// Legacy VGA and bochs VBE ports decode on the console card only; its server holds kCapConsole.
bool legacy_display_ports(uint64_t port, uint64_t len) {
    constexpr uint64_t kVga = 0x3B0, kVgaEnd = 0x3E0, kVbe = 0x1CE, kVbeEnd = 0x1D0;
    return (port < kVgaEnd && port + len > kVga) || (port < kVbeEnd && port + len > kVbe);
}

bool pci_io_bar_grantable(const kern::pci::Bar& b) {
    return (b.flags & abi::kPciBarIo) != 0u && b.size != 0 && b.addr != 0 && b.addr < 0x10000u &&
           b.size <= 0x10000u - b.addr && !legacy_display_ports(b.addr, b.size);
}

bool smbus_class(const PciDevice& d) {
    return (d.cls == abi::kPciClassSerial && d.sub == 0x05u) || (d.cls == abi::kPciClassBridge && d.sub == 0x80u);
}

bool has_io_bar(const PciDevice& d) {
    for (const kern::pci::Bar& b : d.bars)
        if ((b.flags & abi::kPciBarIo) != 0u && b.size != 0) return true;
    return false;
}

// SB800 and later FCH: the PM registers behind 0xCD6/0xCD7, under g_kern_lock like all their users
uint8_t fch_pm_read(uint8_t reg) {
    g_hal->io_write8(hw::fch::kPmIndex, reg);
    return g_hal->io_read8(hw::fch::kPmData);
}

hw::fch::SmbusPm fch_smbus_pm(const PciDevice& d) {
    const hw::fch::SmbusPm p = hw::fch::smbus_pm(d.vendor, d.device, d.rev, 0);
    if (!p.sb800 || !p.ati || !smbus_class(d) || !g_hal->io_read8 || !g_hal->io_write8) return p;
    return hw::fch::smbus_pm(d.vendor, d.device, d.rev, fch_pm_read(hw::fch::kPmSelSel));
}

// SMBus base and enable in the PM registers (Linux piix4_setup_sb800_smba)
uint16_t sb800_smbus_base(const hw::fch::SmbusPm& p, bool aux) {
    const uint8_t reg = hw::fch::smbus_pm_base_reg(p, aux);
    const uint8_t lo = fch_pm_read(reg), hi = fch_pm_read(static_cast<uint8_t>(reg + 1u));
    if (lo == 0xffu && hi == 0xffu) return 0;
    if (p.new_layout) return (lo & 0x10u) ? static_cast<uint16_t>(hi << 8 | (aux ? 0x20u : 0u)) : 0;
    return (lo & 0x01u) ? static_cast<uint16_t>((hi << 8 | lo) & 0xffe0u) : 0;
}

// The ports outside its BARs that the driver of d needs, as the firmware and the kernel left them
void pci_side_spans(const PciDevice& d, kern::Vec<PciDevice::IoSpan>& out) {
    const auto add = [&](uint32_t port, uint32_t len) {
        if (port != 0 && len != 0 && port + len <= 0x10000u) (void)out.push_back({static_cast<uint16_t>(port), static_cast<uint16_t>(len)});
    };
    const auto cfg = [&](uint8_t reg) { return g_hal->pci_read32(d.bus, d.slot, d.func, reg); };
    if (d.cls == abi::kPciClassBridge && d.sub == abi::kPciSubCardBus) {
        for (uint8_t w = 0; w < 2; ++w) {
            const uint32_t base = cfg(static_cast<uint8_t>(0x2cu + 8u * w)) & ~3u, limit = cfg(static_cast<uint8_t>(0x30u + 8u * w)) | 3u;
            if (base != 0 && limit >= base && limit < 0x10000u) add(base, limit - base + 1u);
        }
        return;
    }
    if (!smbus_class(d)) return;
    const bool sbx00 = d.vendor == 0x1002u && d.device == 0x4385u;
    if (const hw::fch::SmbusPm p = fch_smbus_pm(d); p.sb800) {
        // The PM registers stay with the kernel (kDevMapSmbusPm)
        if (!g_hal->io_read8 || !g_hal->io_write8) return;
        add(sb800_smbus_base(p, false), 0x20u);
        if (p.ati || hw::fch::amd_aux(p, d.vendor)) add(sb800_smbus_base(p, true), 0x20u);
        // KERNCZ with an active IMC: its mailbox, to keep the IMC off the bus during block transfers
        if (hw::fch::imc_active(p, d.device, g_hal->pci_read32(d.bus, 0x14u, 3u, 0x40u))) add(hw::fch::kImcIndex, 2u);
        return;
    }
    if (has_io_bar(d)) return; // Intel ICH and later: the host is BAR 4
    add(cfg(0x90u) & 0xfff0u, 16u); // PIIX4 SMBBA, also ATI SB600/SB700 and ServerWorks
    if (sbx00 && (cfg(0x58u) & 1u)) add(cfg(0x58u) & 0xfff0u, 16u); // SB700 auxiliary host
}

// Side ports: not the legacy display ports, nor the I/O BAR of a function bound to another process, nor ISA ports but the IMC's
bool side_span_ok(const PciDevice& d, const PciDevice::IoSpan& s, uint32_t pid) {
    if ((s.port < 0x100u && s.port != 0x3eu) || legacy_display_ports(s.port, s.len)) return false;
    for (const PciDevice& o : g_pci_devs) {
        if (&o == &d || o.owner_pid == pid) continue;
        for (const kern::pci::Bar& b : o.bars)
            if ((b.flags & abi::kPciBarIo) != 0u && b.size != 0 && b.addr < s.port + s.len && s.port < b.addr + b.size) return false;
    }
    return true;
}

// Opens or closes the ports of d in the address space of process pid: its I/O BARs, and for SMBus hosts and CardBus
// bridges the ports they decode outside BARs, read once per binding
void pci_io_bars(PciDevice& d, uint32_t pid, bool allow) {
    if (!g_hal->aspace_io_allow || pid == 0) return;
    const Task* t = find_task_by_id(pid);
    if (!t || t->aspace == hal::kInvalidAspace) {
        if (!allow) d.io_side.release();
        return;
    }
    const auto open = [&](uint32_t port, uint32_t len) {
        if (!allow) {
            g_hal->aspace_io_revoke(t->aspace, port, len);
            return true;
        }
        if (g_hal->aspace_io_allow(t->aspace, port, len)) return true;
        kwrite("[kern] pci %02x:%02x.%u: no ports 0x%x+%u for #%u\n", d.bus, d.slot, d.func, port, len, pid);
        return false;
    };
    for (const kern::pci::Bar& b : d.bars)
        if (pci_io_bar_grantable(b)) open(static_cast<uint32_t>(b.addr), static_cast<uint32_t>(b.size));
    if (allow && d.io_side.empty() && g_hal->pci_read32) {
        pci_side_spans(d, d.io_side);
        for (size_t i = d.io_side.size(); i-- > 0;)
            if (!side_span_ok(d, d.io_side[i], pid)) d.io_side.erase(i);
        if (d.io_side.empty()) d.io_side.release();
    }
    for (size_t i = d.io_side.size(); i-- > 0;)
        if (!open(d.io_side[i].port, d.io_side[i].len)) d.io_side.erase(i);
    if (!allow) d.io_side.release();
}

// Config registers that place side ports: the driver must not move them onto ports of others
bool pci_io_side_reg(const PciDevice& d, uint16_t reg) {
    return smbus_class(d) && (reg == 0x90u || reg == 0x58u);
}

// kDevMapSmbusPm: masked write of a PM register of an SB800/FCH SMBus host, mask 0 reads; returns the previous value.
// Its driver may read the base and enable registers and set the port select bits, kCapSuper any register.
int32_t pci_smbus_pm(const PciDevice& d, const Task& t, uint32_t reg, uint8_t value, uint8_t mask) {
    const bool super = (t.caps & abi::kCapSuper) != 0u;
    if (!super && d.owner_pid != t.pid) return abi::kErrPerm;
    if (reg == abi::kSmbusPmQuery) {
        if (!smbus_class(d)) return abi::kErrInval;
        const hw::fch::SmbusPm p = hw::fch::smbus_pm(d.vendor, d.device, d.rev, 0);
        uint32_t flags = 0;
        if (hw::fch::amd_aux(p, d.vendor) && g_hal->io_read8 && g_hal->io_write8) {
            const uint16_t aux = sb800_smbus_base(p, true);
            if (aux != 0) {
                if (full_port_io(&t)) flags |= abi::kSmbusPmAuxGranted;
                for (const PciDevice::IoSpan& s : d.io_side)
                    if (s.port == aux && s.len == 0x20u) flags |= abi::kSmbusPmAuxGranted;
            }
        }
        if (!g_hal->pci_read32 || !hw::fch::imc_active(p, d.device, g_hal->pci_read32(d.bus, 0x14u, 3u, 0x40u))) return static_cast<int32_t>(flags);
        bool mailbox = full_port_io(&t);
        for (const PciDevice::IoSpan& s : d.io_side) mailbox |= s.port == hw::fch::kImcIndex;
        return static_cast<int32_t>(flags | abi::kSmbusPmImcActive | (mailbox ? abi::kSmbusPmImcMailbox : 0u));
    }
    if (reg > 0xffu) return abi::kErrInval;
    if (!g_hal->io_read8 || !g_hal->io_write8) return abi::kErrNotImpl;
    const hw::fch::SmbusPm p = fch_smbus_pm(d);
    if (!p.sb800 || !smbus_class(d)) return abi::kErrInval;
    uint8_t allowed = 0;
    if (!super && (!hw::fch::smbus_pm_access(p, static_cast<uint8_t>(reg), &allowed) || (mask & ~allowed) != 0u)) return abi::kErrPerm;
    const uint8_t cur = fch_pm_read(static_cast<uint8_t>(reg));
    const uint8_t val = static_cast<uint8_t>((cur & ~mask) | (value & mask));
    if (val != cur) g_hal->io_write8(hw::fch::kPmData, val);
    return cur;
}

// Whether the I/O window pages [port, port + len) hold no ports but those of d and of devices bound to pid.
bool pci_io_window_private(const PciDevice& d, uint64_t port, uint64_t len, uint32_t pid) {
    if (legacy_display_ports(port, len)) return false;
    for (const PciDevice& o : g_pci_devs) {
        if (&o == &d || o.owner_pid == pid) continue;
        for (const kern::pci::Bar& b : o.bars)
            if ((b.flags & abi::kPciBarIo) != 0u && b.size != 0 && b.addr < port + len && port < b.addr + b.size) return false;
    }
    return true;
}

// Map memory BAR n uncached (or write-combining if requested and prefetchable) and describe it in `out`.
// Prefetchable apertures shrink to the available device VA; register BARs are mapped whole or not at all.
void pci_map_bar(Task* t, const PciDevice& d, uint32_t n, bool wc, abi::PciBar& out) {
    const kern::pci::Bar& b = d.bars[n];
    out = abi::PciBar{b.addr, b.size, 0, 0, b.flags, 0};
    const bool io = (b.flags & abi::kPciBarIo) != 0u;
    if ((io && g_boot->pci_io_phys == 0) || b.size == 0 || b.addr == 0) return;
    const uint64_t page_sz = g_boot->page_size;
    const uint64_t phys = (io ? g_boot->pci_io_phys : g_boot->pci_mem_phys) + b.addr;
    const hal::PhysAddr pa = static_cast<hal::PhysAddr>(phys & ~(page_sz - 1u));
    const uint64_t sub = phys - pa;
    if (!io && agp_aperture_closed(t->pid, phys, b.size)) return;
    // Pages of the I/O window are shared: without full port rights they must not reach the ports of others.
    if (io && !full_port_io(t) && !pci_io_window_private(d, b.addr - sub, (sub + b.size + page_sz - 1u) & ~(page_sz - 1u), t->pid)) {
        kwrite("[kern] pci %02x:%02x.%u bar%u: I/O page shared with other ports, not mapped\n", d.bus, d.slot, d.func, n);
        return;
    }
    const bool pref = (b.flags & abi::kPciBarPrefetch) != 0u;
    const bool want_wc = wc && !io;
    const uint32_t attr = hal::kMapDevice | (want_wc ? hal::kMapWriteCombine : 0u);
    uint64_t bytes = (sub + b.size + page_sz - 1u) & ~(page_sz - 1u);
    if (bytes > static_cast<uint64_t>(~static_cast<size_t>(0))) bytes = static_cast<uint64_t>(~static_cast<size_t>(0)) & ~(page_sz - 1u);
    if (want_wc && g_hal->mtrr_add) {
        (void)g_hal->mtrr_add(pa, bytes, hal::MemCacheType::kWriteCombine);
    }
    hal::VirtAddr va = 0;
    int32_t rc = dev_map_alloc(t, pa, bytes, attr, &va);
    while (rc != abi::kErrOk && (pref || want_wc) && bytes > page_sz) {
        bytes = (bytes >> 1) & ~(page_sz - 1u);
        rc = dev_map_alloc(t, pa, bytes, attr, &va);
    }
    if (rc != abi::kErrOk) {
        kwrite("[kern] pci %02x:%02x.%u bar%u: no device VA for %llu bytes\n", d.bus, d.slot, d.func, n,
               static_cast<unsigned long long>(b.size));
        return;
    }
    uint32_t qflags = 0;
    hal::PhysAddr qpa = 0;
    const bool is_wc = g_hal->aspace_query_page && g_hal->aspace_query_page(t->aspace, va, &qpa, &qflags) &&
                       (qflags & hal::kMapWriteCombine) != 0u;
    out.va = static_cast<uint64_t>(va) + sub;
    out.map_size = (bytes - sub < b.size) ? bytes - sub : b.size;
    out.flags |= abi::kPciBarMapped | (is_wc ? abi::kPciBarWc : 0u);
}

const abi::PciIrqRoute* pci_irq_route(const PciDevice& dev) {
    uint32_t pin = g_hal->pci_read32(dev.bus, dev.slot, dev.func, abi::kPciRegIrq) >> 8 & 0xFFu;
    if (pin == 0 || pin > 4) return nullptr;
    for (const PciDevice* d = &dev;; d = &g_pci_devs[static_cast<size_t>(d->parent)]) {
        for (const abi::PciIrqRoute& r : g_pci_routes) if (r.bus == d->bus && r.slot == d->slot && r.pin == pin) return &r;
        if (d->parent < 0) return nullptr;
        pin = (pin - 1u + d->slot) % 4u + 1u; // the bridge rotates the pins by the slot
    }
}

// Interrupt disable and interrupt status came together with PCI 2.3.
bool pci_has_intx_status(const PciDevice& d) {
    const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu;
    g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, cmd ^ abi::kPciCmdIntxOff);
    const uint32_t now = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand);
    g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, cmd);
    return ((now ^ cmd) & abi::kPciCmdIntxOff) != 0;
}

void pci_restore_msi(PciDevice& d);

int32_t pci_set_power_state(PciDevice& d, uint8_t state) {
    if (state != 0u && state != 3u) return abi::kErrInval;
    if (!g_hal || !g_hal->pci_read32 || !g_hal->pci_write32 || d.pm_cap < 0x40u) return abi::kErrNotImpl;
    if (state == 3u && (d.hdr_type != 0u || d.cls == abi::kPciClassBridge)) return abi::kErrPerm;
    const uint8_t pmcsr_reg = static_cast<uint8_t>(d.pm_cap + 4u);
    const uint32_t pmcsr = g_hal->pci_read32(d.bus, d.slot, d.func, pmcsr_reg);
    if (pmcsr == 0xFFFFFFFFu) return abi::kErrIo;
    const uint8_t cur = static_cast<uint8_t>(pmcsr & 0x3u);
    if (cur == state) {
        d.pm_state = cur;
        return abi::kErrOk;
    }
    if (state == 3u) {
        const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu;
        d.pm_saved_cmd = static_cast<uint16_t>(cmd);
        d.pm_saved_hdr = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegHeaderType);
        d.pm_saved_irq = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegIrq);
        if (d.msi_enabled && d.msi_cap >= 0x40u && d.msi_cap <= 0xF0u) {
            for (uint8_t k = 0; k < 4u; ++k) {
                d.pm_saved_msi[k] = g_hal->pci_read32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + k * 4u));
            }
        }
        d.pm_saved_valid = true;
        // Stop bus-mastering DMA before entering D3hot.
        if ((cmd & abi::kPciCmdBusMaster) != 0u) {
            g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, cmd & ~static_cast<uint32_t>(abi::kPciCmdBusMaster));
        }
        g_hal->pci_write32(d.bus, d.slot, d.func, pmcsr_reg, (pmcsr & ~0x8003u) | 0x3u);
        d.pm_state = static_cast<uint8_t>(g_hal->pci_read32(d.bus, d.slot, d.func, pmcsr_reg) & 0x3u);
        d.cmd = static_cast<uint16_t>(g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu);
        return abi::kErrOk;
    }
    // D1/D2/D3hot -> D0
    const bool d3_reset = (cur == 3u) && ((pmcsr & (1u << 3)) == 0u);
    g_hal->pci_write32(d.bus, d.slot, d.func, pmcsr_reg, (pmcsr & ~0x03u) | 0x8000u);
    if (cur == 3u) {
        // PCI PM 1.2 §5.4.1: D3hot -> D0 requires up to 10 ms recovery time.
        const uint64_t wait_ticks = (g_boot && g_boot->timer_freq_hz != 0) ? (g_boot->timer_freq_hz / 100u) : 0u;
        const uint64_t t0 = (g_hal->timer_now && wait_ticks != 0) ? g_hal->timer_now() : 0u;
        for (uint32_t spin = 0; spin < 500000u; ++spin) {
            if (wait_ticks != 0 && (g_hal->timer_now() - t0) >= wait_ticks) break;
            kern::cpu_relax();
        }
    }
    // Restore any BAR cleared by a D3hot->D0 soft reset.
    for (uint32_t bn = 0; bn < abi::kPciNumBars; ++bn) {
        if (d.bars[bn].size == 0 || d.bars[bn].addr == 0) continue;
        const bool is_io = (d.bars[bn].flags & abi::kPciBarIo) != 0u;
        const bool is_64 = !is_io && (d.bars[bn].flags & abi::kPciBarMem64) != 0u && bn + 1u < abi::kPciNumBars;
        const uint8_t reg = static_cast<uint8_t>(abi::kPciRegBar0 + bn * 4u);
        const uint32_t cur_lo = g_hal->pci_read32(d.bus, d.slot, d.func, reg);
        const uint64_t cur_addr = is_io ? (cur_lo & ~0x3u)
                                        : (static_cast<uint64_t>(cur_lo & ~0xFu) |
                                           (is_64 ? (static_cast<uint64_t>(g_hal->pci_read32(d.bus, d.slot, d.func, static_cast<uint8_t>(reg + 4u))) << 32) : 0ULL));
        if (cur_addr == 0u || d3_reset) {
            g_hal->pci_write32(d.bus, d.slot, d.func, reg, static_cast<uint32_t>(d.bars[bn].addr));
            if (is_64) {
                g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(reg + 4u),
                                   static_cast<uint32_t>(d.bars[bn].addr >> 32));
            }
        }
        if (is_64) ++bn;
    }
    if (d.pm_saved_valid) {
        if (d3_reset) {
            g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegHeaderType, d.pm_saved_hdr);
            g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegIrq, d.pm_saved_irq);
            if (d.msi_enabled) pci_restore_msi(d);
        }
        g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, d.pm_saved_cmd);
        d.pm_saved_valid = false;
    }
    d.pm_state = static_cast<uint8_t>(g_hal->pci_read32(d.bus, d.slot, d.func, pmcsr_reg) & 0x3u);
    d.cmd = static_cast<uint16_t>(g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu);
    return abi::kErrOk;
}

void pci_restore_msi(PciDevice& d) {
    if (!d.msi_enabled || !g_hal || !g_hal->pci_read32 || !g_hal->pci_write32 || !pci_responds(d)) return;
    if (d.msi_kind == 1u && d.msi_cap >= 0x40u && d.msi_cap <= 0xF0u) {
        if (d.msix_cap >= 0x40u && d.msix_cap <= 0xF0u) {
            const uint32_t mx = g_hal->pci_read32(d.bus, d.slot, d.func, d.msix_cap);
            if ((mx & (1u << 31)) != 0u) g_hal->pci_write32(d.bus, d.slot, d.func, d.msix_cap, mx & ~(1u << 31));
        }
        const uint32_t w0 = g_hal->pci_read32(d.bus, d.slot, d.func, d.msi_cap);
        const uint32_t mc = w0 >> 16;
        const bool is64 = (mc & (1u << 7)) != 0u;
        const bool has_pvm = (mc & (1u << 8)) != 0u;
        g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 4u), static_cast<uint32_t>(d.msi_addr));
        if (is64) {
            g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 8u), static_cast<uint32_t>(d.msi_addr >> 32));
            g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 12u), d.msi_data);
            if (has_pvm && d.msi_cap <= 0xECu) {
                g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 16u), 0u);
            }
        } else {
            g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 8u), d.msi_data);
            if (has_pvm && d.msi_cap <= 0xF0u) {
                g_hal->pci_write32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.msi_cap + 12u), 0u);
            }
        }
        const uint32_t new_mc = (mc & ~(0x7u << 4)) | 1u;
        g_hal->pci_write32(d.bus, d.slot, d.func, d.msi_cap, (w0 & 0xFFFFu) | (new_mc << 16));
        const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu;
        g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, cmd | (1u << 10));
    } else if (d.msi_kind == 2u && d.msix_cap >= 0x40u && d.msix_cap <= 0xF0u) {
        volatile uint32_t* ent = nullptr;
        if (d.irq < g_irq_lines.size() && g_irq_lines[d.irq].msi == kMsiX && g_irq_lines[d.irq].msix_ctrl) {
            ent = g_irq_lines[d.irq].msix_ctrl - 3u;
        }
        if (ent) {
            const uint32_t cmd = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu;
            g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, cmd | abi::kPciCmdMemSpace | (1u << 10));
            if (d.msi_cap >= 0x40u && d.msi_cap <= 0xF0u) {
                const uint32_t v = g_hal->pci_read32(d.bus, d.slot, d.func, d.msi_cap);
                if (v & (1u << 16)) g_hal->pci_write32(d.bus, d.slot, d.func, d.msi_cap, v & ~(1u << 16));
            }
            ent[3] = 1u;
            ent[0] = static_cast<uint32_t>(d.msi_addr);
            ent[1] = static_cast<uint32_t>(d.msi_addr >> 32);
            ent[2] = d.msi_data;
            ent[3] = 0u;
            const uint32_t w0 = g_hal->pci_read32(d.bus, d.slot, d.func, d.msix_cap);
            const uint32_t mc = ((w0 >> 16) & 0xFFFFu) & ~(1u << 14);
            g_hal->pci_write32(d.bus, d.slot, d.func, d.msix_cap, (w0 & 0xFFFFu) | ((mc | (1u << 15)) << 16));
        }
    }
}

void pci_refresh_pm_states() {
    if (!g_hal || !g_hal->pci_read32) return;
    for (PciDevice& d : g_pci_devs) {
        if (!pci_responds(d)) continue;
        if (d.pm_cap >= 0x40u) {
            const uint32_t pmcsr = g_hal->pci_read32(d.bus, d.slot, d.func, static_cast<uint8_t>(d.pm_cap + 4u));
            d.pm_state = (pmcsr != 0xFFFFFFFFu) ? static_cast<uint8_t>(pmcsr & 0x3u) : 0u;
            d.pm_saved_valid = false;
        }
        if (d.msi_enabled) pci_restore_msi(d);
        d.cmd = static_cast<uint16_t>(g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu);
    }
}

bool irq_claimed(uint32_t irq) { return irq < g_irq_lines.size() && !g_irq_lines[irq].claims.empty(); }

bool pci_driven_by(const PciDevice& d, uint32_t slot) {
    const uint32_t pid = g_tasks[slot].pid;
    return pid != 0 && (pid == d.owner_pid || pid == d.dma_pid);
}

// Its driver claimed the interrupt. The first disk and network card may have one without being bound to it.
bool pci_irq_claimed(const PciDevice& d) {
    if (!irq_claimed(d.irq)) return false;
    if (d.owner_pid == 0 && d.dma_pid == 0) return d.cls == abi::kPciClassStorage || d.cls == abi::kPciClassNetwork;
    for (const IrqClaim& c : g_irq_lines[d.irq].claims) if (pci_driven_by(d, c.slot)) return true;
    return false;
}

// A running driver keeps the interrupt it has, its function only gets the new one for kDevMapPciIntx.
int32_t set_pci_routes(const abi::Sqe& sqe) {
    if constexpr (!kHasPci) return abi::kErrNotImpl;
    const size_t count = sqe.len / sizeof(abi::PciIrqRoute);
    if (!g_hal->irq_of_line || !g_hal->irq_set_mode || !g_hal->pci_read32 || !g_hal->pci_write32) return abi::kErrNotImpl;
    if (count == 0 || sqe.len % sizeof(abi::PciIrqRoute) != 0) return abi::kErrInval;
    kern::Vec<abi::PciIrqRoute> routes;
    for (size_t i = 0; i < count; ++i) {
        abi::PciIrqRoute r{};
        const bool read = copy_from_user(&r, static_cast<hal::VirtAddr>(sqe.addr + i * sizeof(r)), sizeof(r));
        if (read && routes.push_back(r)) continue;
        routes.release();
        return read ? abi::kErrNoMem : abi::kErrPerm;
    }
    g_pci_routes.release();
    g_pci_routes = routes;
    int32_t routed = 0;
    for (PciDevice& d : g_pci_devs) {
        const abi::PciIrqRoute* const r = pci_irq_route(d);
        const hal::IrqId irq = r ? g_hal->irq_of_line(r->line) : 0;
        if (irq == 0) continue;
        if (!g_irq_lines.reserve(irq + 1u)) return abi::kErrNoMem;
        if (!irq_claimed(irq)) g_hal->irq_set_mode(irq, (r->flags & abi::kPciIrqLevel) != 0, (r->flags & abi::kPciIrqLow) != 0);
        if (d.msi_enabled == 0) {
            if (!pci_irq_claimed(d)) d.irq = irq;
            g_irq_lines[d.irq].routed = true;
        }
        d.intx_irq = irq;
        d.intx_status = pci_has_intx_status(d);
        g_irq_lines[irq].routed = true;
        ++routed;
    }
    return routed;
}

uint32_t platform_cap(uint32_t kind) {
    if (kind == abi::kPlatformSun8iEmac || kind == abi::kPlatformBcmGenet || kind == abi::kPlatformBcmSdioWifi ||
        kind == abi::kPlatformStarFiveGmac || kind == abi::kPlatformMagicst2Lan ||
        kind == abi::kPlatformDavicomDm9000 || kind == abi::kPlatformCadenceGem)
        return kCapNet;
    if (kind == abi::kPlatformSunxiMmc || kind == abi::kPlatformSdhci || kind == abi::kPlatformDwMmc ||
        kind == abi::kPlatformEspScsi || kind == abi::kPlatformMagicst2Scsi || kind == abi::kPlatformMagicst2Dma ||
        kind == abi::kPlatformMagicst2Fdc || kind == abi::kPlatformIngenicMmc || kind == abi::kPlatformBcmSdhost ||
        kind == abi::kPlatformIngenicNand || kind == abi::kPlatformBusNand)
        return kCapBlk;
    if (kind == abi::kPlatformBcmI2c || kind == abi::kPlatformSunxiTwi ||
        kind == abi::kPlatformJh7110I2c || kind == abi::kPlatformAppleI2c || kind == abi::kPlatformBfinSpi ||
        kind == abi::kPlatformBfinTwi)
        return kCapServer;
    if (kind == abi::kPlatformBcmThermal) return abi::kCapSuper; // the mailbox also sets clocks and voltages
    return kCapConsole;
}

// Whether a task with these capabilities may drive the device before it owns it
static bool pci_class_allowed(const PciDevice& d, uint32_t caps) {
    uint32_t want = 0;
    if (d.cls == abi::kPciClassStorage) want = kCapBlk;
    else if (d.cls == abi::kPciClassNetwork) want = kCapNet;
    else if (d.cls == abi::kPciClassDisplay || d.cls == abi::kPciClassMultimedia) want = kCapConsole;
    else if (d.cls == 0x08u && d.sub == 0x05u) want = kCapBlk; // SD host
    else if (d.cls == abi::kPciClassSerial && (d.sub == 0x00u || d.sub == 0x04u)) want = kCapBlk; // FireWire, Fibre Channel
    else if (d.cls == abi::kPciClassSerial && d.sub == 0x03u) want = kCapConsole | kCapBlk | kCapNet; // USB
    if (d.vendor == abi::kPciVendVirtio && d.device == abi::kPciDevVirtioInpModern) want |= kCapConsole;
    if (d.vendor == abi::kPciVendVirtio && (d.device == 0x1009u || d.device == 0x1049u)) want |= kCapBlk; // 9P
    return (caps & (want | abi::kCapSuper)) != 0;
}

// A device belongs to its driver, one without a driver to all servers with the right for its class.
bool pci_allowed(const PciDevice& d, const Task& t) {
    if (d.owner_pid != 0) return d.owner_pid == t.pid || (t.caps & abi::kCapSuper) != 0;
    return pci_class_allowed(d, t.caps);
}

bool task_owns_pci_dev(uint32_t tid, uint32_t match_irq) {
    if (tid == 0) return false;
    for (size_t i = 0; i < g_pci_devs.size(); ++i) {
        if (g_pci_devs[i].owner_pid == tid &&
            (match_irq == 0 || g_pci_devs[i].irq == match_irq)) {
            return true;
        }
    }
    return false;
}

// If [va, va + bytes) intersects a VMA, SHM mapping, device mapping, or any other mapped page of
// m's address space, sets *next to a VA above va where the conflict ends and returns true.
bool va_range_conflict(const Task& m, hal::VirtAddr va, hal::VirtAddr bytes, hal::VirtAddr* next) {
    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr end = va + bytes;
    if (const Vma* v = m.vm.first_overlap(va, end, page_sz)) {
        *next = kern::VmMap::extent_end(*v, page_sz);
        return true;
    }
    if (const kern::ShmRef* r = m.vm.shm_overlap(va, end, page_sz)) {
        *next = kern::VmMap::shm_extent_end(*r, page_sz);
        // File mappings can place thousands of single-page SHMs side by side.
        // Skip adjacent mappings in one pass instead of restarting the search
        // for each page. SHMs are ordered by id, so a gap still needs a retry.
        for (const auto& adj : m.vm.shms)
            if (adj.va == *next) *next = kern::VmMap::shm_extent_end(adj, page_sz);
        return true;
    }
    if (dev_va_overlaps(m.aspace, va, bytes, next)) return true;
    // ELF segments, rings, DMA buffers and fixed MMIO are only visible in the page tables (or the owned list).
    if (g_hal && g_hal->aspace_query_page && m.aspace != hal::kInvalidAspace) {
        for (hal::VirtAddr p = va; p < end; p += page_sz) {
            hal::PhysAddr pa = 0;
            uint32_t fl = 0;
            if (g_hal->aspace_query_page(m.aspace, p, &pa, &fl)) {
                *next = p + page_sz;
                return true;
            }
        }
    } else {
        for (size_t i = 0; i < m.owned.size(); ++i) {
            const hal::VirtAddr ova = m.owned[i].va;
            if (ova != 0 && ova >= va && ova < end) {
                *next = ova + page_sz;
                return true;
            }
        }
    }
    return false;
}

} // namespace kern_int
