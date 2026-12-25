// Broadcom NetXtreme II BCM5709 copper, one L2 queue per function.
// SPDX-License-Identifier: GPL-2.0-only
// Register programming and firmware protocol based on Linux bnx2.c
// Copyright (c) 2004-2014 Broadcom Corporation
// Copyright (c) 2014-2015 QLogic Corporation
#include "boot.h"
#include "queue.h"
#include "regs.h"
#include "common/klog.h"
#include "common/read_all.h"
#include "drivers/nic.h"

namespace net {
namespace {
using namespace bnx2;

constexpr uint32_t kRxMailbox = 0x10000, kTxMailbox = 0x11000; // CID 0 and 16
struct Device {
    NicDev base;
    uintptr_t mmio;
    Port port;
    uint32_t chip;
    uint16_t sequence, pulse, acknowledged;
    uint64_t last_poll;
    LinkMode negotiated;
    Queue tx, rx;
    uint64_t rings, status_pa, context;
    volatile uint16_t* status;

    uint32_t read(uint32_t off) const { return *reinterpret_cast<volatile uint32_t*>(mmio + off); }
    void write(uint32_t off, uint32_t v) { *reinterpret_cast<volatile uint32_t*>(mmio + off) = v; }
    void doorbell(uint32_t index, uint32_t bytes, const Queue& q) {
        nic_mb();
        *reinterpret_cast<volatile uint16_t*>(mmio + index) = q.producer;
        write(bytes, q.sequence);
    }
    uint32_t get(uint32_t off) {
        write(kWindowAddr, off);
        return read(kWindowData);
    }
    void put(uint32_t off, uint32_t v) {
        write(kWindowAddr, off);
        write(kWindowData, v);
    }
    bool wait_clear(uint32_t off, uint32_t mask) {
        for (unsigned n = 0; n < 10000; ++n)
            if (!(read(off) & mask)) return true;
        return false;
    }
    bool ctx(uint32_t off, uint32_t v) {
        write(CTX_CTX_DATA, v);
        write(CTX_CTX_CTRL, off | CTX_CTX_CTRL_WRITE_REQ);
        return wait_clear(CTX_CTX_CTRL, CTX_CTX_CTRL_WRITE_REQ);
    }
    bool sync(abi::IoRing& ring, uint32_t stage) {
        const uint32_t msg = DRV_MSG_CODE_RESET | stage | ++sequence;
        put(port.shared + DRV_MB, msg);
        for (unsigned i = 0; i < 100; ++i) {
            usr::sleep_ms(ring, 10);
            uint32_t reply = get(port.shared + FW_MB);
            if ((reply & 0xffffu) == sequence) return !(reply & FW_MSG_STATUS_MASK);
        }
        return false;
    }
    // In the little-endian legacy status block the completion index is the
    // upper half of the word at offset 52. Acknowledge only this snapshot.
    // net-srv rechecks the RX consumer after arming, before going to sleep.
    void rearm(bool initial = false) {
        const uint16_t index = status[27];
        if (!initial && index == acknowledged) return;
        nic_mb();
        const uint32_t ack = PCICFG_INT_ACK_CMD_INDEX_VALID | index;
        write(PCICFG_INT_ACK_CMD, ack | PCICFG_INT_ACK_CMD_MASK_INT);
        write(PCICFG_INT_ACK_CMD, ack);
        acknowledged = index;
    }

    bool drain(abi::IoRing& ring) {
        write(PCICFG_INT_ACK_CMD, PCICFG_INT_ACK_CMD_MASK_INT);
        write(MISC_NEW_CORE_CTL, read(MISC_NEW_CORE_CTL) & ~MISC_NEW_CORE_CTL_DMA_ENABLE);
        if (read(MISC_NEW_CORE_CTL) & MISC_NEW_CORE_CTL_DMA_ENABLE) return false;
        for (unsigned i = 0; i < 100; ++i) {
            usr::sleep_ms(ring, 1);
            if (!(read(PCICFG_DEVICE_CONTROL) & PCICFG_DEVICE_STATUS_NO_PEND)) return true;
        }
        return false;
    }
    bool reset(abi::IoRing& ring) {
        write(kConfig, kWindowEnable | PCICFG_MISC_CONFIG_TARGET_MB_WORD_SWAP);
        sequence = static_cast<uint16_t>(get(port.shared + FW_MB));
        // Older bootcode does not acknowledge WAIT0. WAIT1 and WAIT2 are mandatory.
        (void)sync(ring, DRV_MSG_DATA_WAIT0);
        put(port.shared + DRV_RESET_SIGNATURE, DRV_RESET_SIGNATURE_MAGIC);
        (void)read(kMiscId);
        write(MISC_COMMAND, MISC_COMMAND_SW_RESET);
        (void)read(MISC_COMMAND);
        usr::sleep_ms(ring, 1);
        write(kConfig, kWindowEnable | PCICFG_MISC_CONFIG_TARGET_MB_WORD_SWAP);
        return read(PCI_SWAP_DIAG0) == 0x01020304 && sync(ring, DRV_MSG_DATA_WAIT1);
    }

    bool init_context() {
        write(DMA_CONFIG, DMA_CONFIG_DATA_BYTE_SWAP | DMA_CONFIG_DATA_WORD_SWAP | DMA_CONFIG_CNTL_WORD_SWAP |
                          (5u << 12) | (3u << 16) | (2u << 20) | (1u << 11));
        write(MISC_ENABLE_SET_BITS, MISC_ENABLE_SET_BITS_HOST_COALESCE_ENABLE |
              MISC_ENABLE_STATUS_BITS_RX_V2P_ENABLE | MISC_ENABLE_STATUS_BITS_CONTEXT_ENABLE);
        write(CTX_COMMAND, CTX_COMMAND_ENABLED | CTX_COMMAND_MEM_INIT | (1u << 12) | (4u << 16));
        if (!wait_clear(CTX_COMMAND, CTX_COMMAND_MEM_INIT)) return false;
        for (unsigned i = 0; i < 2; ++i) {
            uint64_t pa = context + i * 4096;
            write(CTX_HOST_PAGE_TBL_DATA0, static_cast<uint32_t>(pa) | CTX_HOST_PAGE_TBL_DATA0_VALID);
            write(CTX_HOST_PAGE_TBL_DATA1, pa >> 32);
            write(CTX_HOST_PAGE_TBL_CTRL, i | CTX_HOST_PAGE_TBL_CTRL_WRITE_REQ);
            if (!wait_clear(CTX_HOST_PAGE_TBL_CTRL, CTX_HOST_PAGE_TBL_CTRL_WRITE_REQ)) return false;
        }
        return true;
    }

    void load(const uint8_t* mips, const uint8_t* rv) {
        for (unsigned i = 0; i < 2; ++i) {
            const auto* entry = rv + 44 * i;
            const auto* code = rv + abi::rd_be32(entry + 8);
            const uint32_t patch = abi::rd_be32(entry + 12);
            for (uint32_t j = 0; j < abi::rd_be32(entry + 4); j += 8) {
                uint32_t lo = abi::rd_be32(code + j + 4);
                if (patch == j / 4 + 1) lo = (lo & 0xffff0000u) | kDepth;
                write(RV2P_INSTR_HIGH, abi::rd_be32(code + j));
                write(RV2P_INSTR_LOW, lo);
                write(i ? RV2P_PROC2_ADDR_CMD : RV2P_PROC1_ADDR_CMD, (1u << 31) | (j / 8));
            }
            write(RV2P_COMMAND, i ? RV2P_COMMAND_PROC2_RESET : RV2P_COMMAND_PROC1_RESET);
        }
        // Start receive, transmit, patch-up, completion and command CPUs in order.
        constexpr struct { unsigned index, mode, scratch; } cpus[] = {
            {2, RXP_CPU_MODE, RXP_SCRATCH}, {4, TXP_CPU_MODE, TXP_SCRATCH}, {3, TPAT_CPU_MODE, TPAT_SCRATCH},
            {0, COM_CPU_MODE, COM_SCRATCH}, {1, CP_CPU_MODE, CP_SCRATCH}
        };
        for (auto cpu : cpus) {
            const auto* entry = mips + 40 * cpu.index;
            constexpr unsigned halt = 1u << 10;
            put(cpu.mode, get(cpu.mode) | halt);
            put(cpu.mode + 4, 0xffffff);
            for (unsigned j = 0; j < 3; ++j) {
                const auto* section = entry + 4 + 12 * j;
                const uint32_t length = abi::rd_be32(section + 4);
                if (!length) continue;
                const uint32_t dest = cpu.scratch + (abi::rd_be32(section) - 0x08000000);
                const auto* data = mips + abi::rd_be32(section + 8);
                for (unsigned k = 0; k < length; k += 4) put(dest + k, abi::rd_be32(data + k));
            }
            put(cpu.mode + 0x20, 0); // clear prefetched instruction
            put(cpu.mode + 0x1c, abi::rd_be32(entry));
            put(cpu.mode + 4, 0xffffff);
            put(cpu.mode, get(cpu.mode) & ~halt);
        }
    }

    void configure() {
        write(EMAC_MAC_MATCH0, port.mac_hi);
        write(EMAC_MAC_MATCH1, port.mac_lo);
        uint32_t mq = (read(MQ_CONFIG) & ~MQ_CONFIG_KNL_BYP_BLK_SIZE) | MQ_CONFIG_BIN_MQ_MODE;
        if ((chip & 0xf000) == 0) mq |= MQ_CONFIG_HALT_DIS;
        write(MQ_CONFIG, mq);
        write(MQ_KNL_BYP_WIND_START, 0x410000);
        write(MQ_KNL_WIND_END, 0x410000);
        write(RV2P_CONFIG, 4u << 24); // 4 KiB pages
        write(TBDR_CONFIG, (read(TBDR_CONFIG) & ~TBDR_CONFIG_PAGE_SIZE) | (4u << 24) | 0x40);
        write(EMAC_BACKOFF_SEED, (abi::rd_le32(base.mac) & 0xffffff) + (abi::rd_le32(base.mac + 2) >> 8));
        write(EMAC_RX_MTU_SIZE, 1518);
        put(RBUF_CONFIG, 54 | (66u << 16)); // standard MTU watermarks
        put(RBUF_CONFIG2, 5 | (30u << 16));
        put(RBUF_CONFIG3, 18 | (30u << 16));

        // Keep interrupts masked until the queues and IRQ handler are ready.
        write(HC_STATUS_ADDR_L, static_cast<uint32_t>(status_pa));
        write(HC_STATUS_ADDR_H, status_pa >> 32);
        write(HC_STATISTICS_ADDR_L, static_cast<uint32_t>(status_pa + 4096));
        write(HC_STATISTICS_ADDR_H, (status_pa + 4096) >> 32);
        write(HC_TX_QUICK_CONS_TRIP, 0x10001);
        write(HC_RX_QUICK_CONS_TRIP, 0x10001);
        write(HC_TX_TICKS, 0x100010);
        write(HC_RX_TICKS, 0x100010);
        write(HC_STATS_TICKS, 0);
        write(HC_CONFIG, HC_CONFIG_RX_TMR_MODE | HC_CONFIG_TX_TMR_MODE);
        put(FW_RX_LOW_LATENCY, 1);
        write(HC_COMMAND, HC_COMMAND_CLR_STAT_NOW);
        write(EMAC_RX_MODE, EMAC_RX_MODE_KEEP_VLAN_TAG | EMAC_RX_MODE_SORT_MODE);
        const uint32_t filter = 1 | RPM_SORT_USER0_BC_EN | RPM_SORT_USER0_MC_EN;
        write(RPM_SORT_USER0, 0);
        write(RPM_SORT_USER0, filter);
        write(RPM_SORT_USER0, filter | RPM_SORT_USER0_ENA);
    }

    bool start_queues() {
        write(TSCH_TSS_CFG, 0);
        write(RLUP_RSS_CONFIG, 0);
        put(RXP_SCRATCH_RSS_TBL_SZ, 0);
        constexpr uint32_t txcid = 16u << 7;
        if (!ctx(txcid + L2CTX_TYPE_XI, L2CTX_TYPE_TYPE_L2 | L2CTX_TYPE_SIZE_L2) ||
            !ctx(txcid + L2CTX_CMD_TYPE_XI, 8u << 16) ||
            !ctx(txcid + L2CTX_TBDR_BHADDR_HI_XI, rings >> 32) ||
            !ctx(txcid + L2CTX_TBDR_BHADDR_LO_XI, static_cast<uint32_t>(rings)) ||
            !ctx(L2CTX_CTX_TYPE, L2CTX_CTX_TYPE_CTX_BD_CHN_TYPE_VALUE | L2CTX_CTX_TYPE_SIZE_L2 | 0x200))
            return false;
        write(MQ_MAP_L2_5, read(MQ_MAP_L2_5) | MQ_MAP_L2_5_ARM);
        if (!ctx(L2CTX_PG_BUF_SIZE, 0) || !ctx(L2CTX_NX_BDHADDR_HI, (rings + 4096) >> 32) ||
            !ctx(L2CTX_NX_BDHADDR_LO, static_cast<uint32_t>(rings + 4096))) return false;
        *reinterpret_cast<volatile uint16_t*>(mmio + kRxMailbox + L2CTX_HOST_PG_BDIDX) = 0;
        doorbell(kRxMailbox + L2CTX_HOST_BDIDX, kRxMailbox + L2CTX_HOST_BSEQ, rx);
        return true;
    }

    bool mdio(unsigned reg, uint16_t& value, bool store = false) {
        const uint32_t cmd = store ? EMAC_MDIO_COMM_COMMAND_WRITE | value : EMAC_MDIO_COMM_COMMAND_READ;
        write(EMAC_MDIO_COMM, EMAC_MDIO_COMM_START_BUSY | EMAC_MDIO_COMM_DISEXT | cmd | (1u << 21) | (reg << 16));
        if (!wait_clear(EMAC_MDIO_COMM, EMAC_MDIO_COMM_START_BUSY)) return false;
        uint32_t reply = read(EMAC_MDIO_COMM);
        if (!store) value = static_cast<uint16_t>(reply);
        return !(reply & EMAC_MDIO_COMM_FAIL);
    }

    bool start_phy(abi::IoRing& ring) {
        write(EMAC_MDIO_MODE, read(EMAC_MDIO_MODE) & ~(EMAC_MDIO_MODE_AUTO_POLL | EMAC_MDIO_MODE_CLAUSE_45_XI));
        usr::sleep_ms(ring, 1);
        uint16_t id = 0, adv = 0x1e1, gig = 0x200, restart = 0x1200;
        return mdio(2, id) && id && id != 0xffff && mdio(4, adv, true) &&
               mdio(9, gig, true) && mdio(0, restart, true);
    }

    LinkMode apply_link(uint16_t gig, uint16_t partner) {
        // start_phy advertises 1000/full and both duplex modes at 100 and 10.
        LinkMode link{};
        if (gig & 0x800) link = {1000, true};
        else if (partner & 0x180) link = {100, (partner & 0x100) != 0};
        else if (partner & 0x60) link = {10, (partner & 0x40) != 0};
        else return {};
        uint32_t mode = read(EMAC_MODE) & ~(EMAC_MODE_PORT | EMAC_MODE_HALF_DUPLEX | EMAC_MODE_MAC_LOOP |
                                           EMAC_MODE_FORCE_LINK | EMAC_MODE_25G_MODE);
        mode |= link.mbps == 1000 ? EMAC_MODE_PORT_GMII : link.mbps == 100 ? EMAC_MODE_PORT_MII : EMAC_MODE_PORT_MII_10M;
        if (!link.full_duplex) mode |= EMAC_MODE_HALF_DUPLEX;
        write(EMAC_TX_LENGTHS, 0x2620);
        write(EMAC_MODE, mode);
        return link;
    }

    LinkMode update_link() {
        uint16_t bmsr = 0, partner = 0, gig = 0;
        // BMSR link status latches low until read.
        if (!mdio(1, bmsr) || !mdio(1, bmsr) || (bmsr & 0x24) != 0x24 || bmsr == 0xffff ||
            !mdio(10, gig) || !mdio(5, partner)) return {};
        return apply_link(gig, partner);
    }

    void service() {
        uint64_t now = 0;
        if (abi::vdso_monotonic_us(&now) && last_poll && now - last_poll < 200000) return;
        last_poll = now;
        put(port.shared + DRV_PULSE_MB, ++pulse & DRV_PULSE_SEQ_MASK);
        // Refresh the status block even if the interrupt mask suppresses coalescing.
        if (!base.irq_id || base.irq_wait_broken) write(HC_COMMAND, HC_COMMAND_COAL_NOW_WO_INT);
        negotiated = update_link();
    }
};

int32_t set_mac(NicDev* nic, const uint8_t mac[6]) {
    auto& d = *reinterpret_cast<Device*>(nic);
    // Only change the live unicast filter. The bond restores nic->mac on detach.
    const uint32_t hi = abi::rd_be16(mac), lo = abi::rd_be32(mac + 2);
    d.write(EMAC_MAC_MATCH0, hi);
    d.write(EMAC_MAC_MATCH1, lo);
    return (d.read(EMAC_MAC_MATCH0) & 0xffff) == hi && d.read(EMAC_MAC_MATCH1) == lo ? abi::kErrOk : abi::kErrIo;
}

void transmit(NicDev* nic, abi::IoRing&, const uint8_t* frame, size_t len) {
    auto& d = *reinterpret_cast<Device*>(nic);
    if (!frame || !len || len > 1518) return;
    auto& q = d.tx;
    if (!q.tx_room(d.status[5])) return;
    nic_mb();
    uint8_t* dst = q.data + (q.producer & 255) * kStride;
    nic_fast_copy(dst, frame, len);
    while (len < 60) dst[len++] = 0;
    q.post(static_cast<uint32_t>(len), 0xc0); // START | END
    d.doorbell(kTxMailbox + L2CTX_TX_HOST_BIDX, kTxMailbox + L2CTX_TX_HOST_BSEQ, q);
}

bool pending(const NicDev* nic) {
    const auto& d = *reinterpret_cast<const Device*>(nic);
    return d.rx.consumer != normalize(d.status[9]);
}

bool receive(NicDev* nic, const volatile uint8_t** frame, uint32_t* len, uint32_t* token) {
    auto& d = *reinterpret_cast<Device*>(nic);
    if (!pending(nic)) return false;
    nic_mb();
    auto& q = d.rx;
    *token = q.consumer & 255;
    const uint8_t* buf = q.data + *token * kStride;
    *len = frame_size(abi::rd_le32(buf), abi::rd_le16(buf + 10));
    *frame = *len ? buf + kRxOffset : nullptr;
    q.consumer = next(q.consumer);
    return true;
}

void repost(NicDev* nic, uint32_t token) {
    auto& d = *reinterpret_cast<Device*>(nic);
    if ((d.rx.producer & 255u) != token) return;
    d.rx.post(kStride, 0xc); // START | END
    d.doorbell(kRxMailbox + L2CTX_HOST_BDIDX, kRxMailbox + L2CTX_HOST_BSEQ, d.rx);
    ++nic->rx_reposted;
}

void stop(NicDev* nic, abi::IoRing& ring) {
    auto& d = *reinterpret_cast<Device*>(nic);
    if (!d.drain(ring)) {
        // Never recycle a buffer while the PCI function might still own it.
        nic->dma = nullptr;
        usr::KlogLine(ring).s("bnx2: DMA drain timeout, quarantined buffers");
    }
}

bool allocate(Device& d, abi::IoRing& ring) {
    auto alloc = [&](unsigned size, uint64_t& pa) { return nic_dma_alloc(&d.base, ring, size, &pa); };
    d.tx.desc = reinterpret_cast<Descriptor*>(alloc(8192, d.rings));
    d.status = reinterpret_cast<volatile uint16_t*>(alloc(8192, d.status_pa));
    d.rx.data = reinterpret_cast<uint8_t*>(alloc(256 * kStride, d.rx.data_pa));
    d.tx.data = reinterpret_cast<uint8_t*>(alloc(256 * kStride, d.tx.data_pa));
    if (!d.tx.desc || !d.status || !d.rx.data || !d.tx.data || !alloc(8192, d.context)) return false;
    d.rx.desc = d.tx.desc + 256;
    d.tx.desc[kDepth].set(d.rings, 0, 0);
    d.rx.desc[kDepth].set(d.rings + 4096, 0, 0);
    for (unsigned i = 0; i < kDepth; ++i) d.rx.post(kStride, 0xc);
    nic_mb();
    return true;
}

#include "bnx2_firmware.h"

#ifndef KRNL_BNX2_EMBEDDED
constexpr char kMipsPath[] = "/lib/firmware/bnx2/bnx2-mips-09-6.2.1b.fw";

bool firmware(abi::IoRing& ring, const char* path, bool mips, usr::Vec<char>& data) {
    return usr::read_all(ring, path, data) &&
           valid_image(reinterpret_cast<const uint8_t*>(data.data()), data.size() - 1, mips);
}
#endif
} // namespace

bool bnx2_firmware_ready(abi::IoRing& ring) {
#ifdef KRNL_BNX2_EMBEDDED
    (void)ring;
    return true;
#else
    const int32_t fd = usr::p9_open(ring, kMipsPath, abi::kOpenRead);
    if (fd < 0) return false;
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 108));
    return true;
#endif
}

NicDev* probe_bnx2_pci(abi::IoRing& ring, const abi::PciDevInfo& p) {
    if (p.vendor != abi::kPciVendBroadcom || p.device != abi::kPciDevBcm5709 || abi::is_big_endian()) return nullptr;
    usr::KlogLine log(ring);
    log.s("bnx2: ").x(p.bus, 2).s(":").x(p.slot, 2).s(".").u(p.func);
    NicProbe<Device> probe(ring);
    if (!probe.dev) return nullptr;
    auto& d = *probe.dev;
    d.mmio = abi::pci_bar_va(p, 0);
    if (!d.mmio || !abi::pci_bar_is_mem(p, 0) || p.bar[0].map_size < kTxMailbox + L2CTX_TX_HOST_BSEQ + 4) {
        log.s(" BAR0 unavailable");
        return nullptr;
    }
    d.chip = d.read(kMiscId);
    log.s(" chip=").x(d.chip);
    if ((d.chip >> 16) != 0x5709 || !read_port(d, d.port)) {
        log.s(" invalid chip or MCP shared memory");
        return nullptr;
    }
#ifdef KRNL_BNX2_EMBEDDED
    const bool early = early_revision(d.chip);
    const uint8_t* mips_data = mips;
    const uint8_t* rv_data = early ? rv_ax : rv;
    if (!valid_image(mips_data, sizeof(mips), true) ||
        !valid_image(rv_data, early ? sizeof(rv_ax) : sizeof(rv), false)) return nullptr;
    log.s(" embedded firmware");
#else
    usr::Vec<char> mips, rv;
    if (!firmware(ring, kMipsPath, true, mips) ||
        !firmware(ring, early_revision(d.chip) ? "/lib/firmware/bnx2/bnx2-rv2p-09ax-6.0.17.fw" :
                  "/lib/firmware/bnx2/bnx2-rv2p-09-6.0.17.fw", false, rv)) {
        log.s(" firmware missing or invalid");
        return nullptr;
    }
    const auto* mips_data = reinterpret_cast<const uint8_t*>(mips.data());
    const auto* rv_data = reinterpret_cast<const uint8_t*>(rv.data());
#endif
    abi::wr_be16(d.base.mac, static_cast<uint16_t>(d.port.mac_hi));
    abi::wr_be32(d.base.mac + 2, d.port.mac_lo);
    if (!allocate(d, ring)) {
        log.s(" DMA allocation failed");
        return nullptr;
    }
    if (!d.drain(ring) || !d.reset(ring)) {
        log.s(" reset/WAIT1 failed");
        return nullptr;
    }
    d.write(PCICFG_INT_ACK_CMD, PCICFG_INT_ACK_CMD_MASK_INT);
    if (!d.init_context()) {
        log.s(" context setup failed");
        return nullptr;
    }
    d.load(mips_data, rv_data);
    d.configure();
    usr::pci_dma_on(ring, p);
    uint16_t command = 0;
    if (!usr::pci_cfg_read16(ring, abi::pci_encode_bdf(p.bus, p.slot, p.func), abi::kPciRegCommand, &command) ||
        !(command & abi::kPciCmdBusMaster)) {
        log.s(" bus mastering disabled");
        return nullptr;
    }
    d.write(MISC_NEW_CORE_CTL, d.read(MISC_NEW_CORE_CTL) | MISC_NEW_CORE_CTL_DMA_ENABLE);
    if (!d.sync(ring, DRV_MSG_DATA_WAIT2)) {
        log.s(" WAIT2 failed");
        stop(&d.base, ring);
        return nullptr;
    }
    d.write(MISC_ENABLE_SET_BITS, MISC_ENABLE_DEFAULT);
    (void)d.read(MISC_ENABLE_SET_BITS);
    usr::sleep_ms(ring, 1);
    if (!d.start_queues()) {
        log.s(" ring context failed");
        stop(&d.base, ring);
        return nullptr;
    }
    if (!d.start_phy(ring)) {
        log.s(" PHY setup failed MDIO=").x(d.read(EMAC_MDIO_COMM));
        stop(&d.base, ring);
        return nullptr;
    }
    d.base.name = "bnx2";
    d.base.rx_ring_size = kDepth;
    d.base.needs_rx_poll_sleep = true;
    d.base.tx_frame = transmit;
    d.base.tx_poll = [](NicDev* nic) { reinterpret_cast<Device*>(nic)->service(); };
    d.base.rx_has_pending = pending;
    d.base.rx_pop = receive;
    d.base.rx_repost = repost;
    d.base.link_up = [](NicDev* nic) {
        auto& dev = *reinterpret_cast<Device*>(nic);
        dev.service();
        return dev.negotiated.mbps != 0;
    };
    d.base.link_mode = [](NicDev* nic) { return reinterpret_cast<Device*>(nic)->negotiated; };
    d.base.set_mac = set_mac;
    d.base.stop = stop;
    if (nic_claim_irq(&d.base, ring, p.irq)) {
        d.base.ack_irq = [](NicDev* nic) { reinterpret_cast<Device*>(nic)->rearm(); };
        d.rearm(true);
        d.write(HC_COMMAND, HC_COMMAND_COAL_NOW);
        log.s(" irq=").u(p.irq);
    } else {
        log.s(" polling");
    }
    log.s(" queues started, negotiating link");
    return probe.done();
}
} // namespace net
