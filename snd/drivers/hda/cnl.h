// SPDX-License-Identifier: GPL-2.0-only
// Cannon Lake-LP SOF IPC3 loader. Only enabled by a supplied boot module.
// Included in the HDA driver's anonymous namespace.
bool cnl_has_array(abi::IoRing& ring) {
    usr::Vec<char> table;
    if (!usr::read_all(ring, "/dev/acpi/tables/NHLT", table) || table.failed() || table.size() < 38) return false;
    auto* t = reinterpret_cast<const uint8_t*>(table.data());
    size_t end = table.size() - 1; // read_all appends NUL
    if (abi::rd_le32(t) != 0x544c484eu || abi::rd_le32(t + 4) != end) return false;
    uint8_t sum = 0;
    for (size_t i = 0; i < end; ++i) sum += t[i];
    if (sum) return false;
    size_t off = 37;
    for (unsigned i = 0; i < t[36]; ++i) {
        if (end - off < 23) return false;
        const auto* ep = t + off;
        uint32_t len = abi::rd_le32(ep);
        if (len < 23 || len > end - off) return false;
        // DMIC link, capture direction, microphone array device config.
        if (ep[4] == 2 && ep[17] == 1 && len >= 27 && abi::rd_le32(ep + 19) >= 3 &&
            ep[24] == 1 && (ep[25] & 15u) == 0x0d) {
            const size_t config = abi::rd_le32(ep + 19);
            if (config > len - 24) return false;
            size_t pos = 23 + config;
            const unsigned formats = ep[pos++];
            for (unsigned j = 0; j < formats; ++j) {
                if (len - pos < 44) return false;
                const uint32_t extra = abi::rd_le32(ep + pos + 40);
                if (extra > len - pos - 44) return false;
                if (abi::rd_le16(ep + pos + 2) == 4 && abi::rd_le32(ep + pos + 4) == 48000) return true;
                pos += 44 + extra;
            }
        }
        off += len;
    }
    return false;
}

bool cnl_probe(HdaDev* d, abi::IoRing& ring, const abi::PciDevInfo& p) {
    const uintptr_t dsp = abi::pci_bar_va(p, 4), h = d->mmio, sd = d->osd;
    if (!dsp || p.bar[4].map_size < 0x100000 || p.bar[0].map_size < 0x4000 || !d->isd) return true;
    usr::Vec<char> fw;
    if (!usr::read_all(ring, "/boot/sof-cnl.ri", fw)) return true;
    if (!cnl_has_array(ring)) {
        usr::KlogLine(ring).s("[mic] no NHLT array");
        return true;
    }
    auto* bytes = reinterpret_cast<const uint8_t*>(fw.data());
    if (fw.failed() || fw.size() < 17 || abi::rd_le32(bytes) != 0x6e614d58u) return true;
    const uint32_t skip = abi::rd_le32(bytes + 4);
    if (skip < 16 || skip >= fw.size() - 1) return true;
    const size_t len = fw.size() - 1 - skip;
    // Skip the extended manifest. The ROM expects the signed $CPD payload.
    if (len > 255 * 4096 || (len & 4095) || abi::rd_le32(bytes + skip) != 0x44504324u) return true;
    uintptr_t pp = 0, spb = 0;
    for (unsigned a = r16(h, 0x14), i = 0; i < 16 && a && !(a & 3) && a < 0x3f00; ++i) {
        const uint32_t cap = r32(h, a);
        if (((cap >> 16) & 4095) == 3) pp = h + a + 4;
        if (((cap >> 16) & 4095) == 4) spb = h + a + 4;
        a = cap & 65535;
    }
    if (!pp || !spb) return true;
    uint64_t va = 0, pa = 0;
    auto sq = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, len + 4096, abi::kDmaWc, 221);
    sq.aux[0] = reinterpret_cast<uintptr_t>(&pa);
    sq.aux[1] = reinterpret_cast<uintptr_t>(&va);
    sq.aux[2] = uint64_t{1} << 32;
    if (usr::ring_call(ring, sq)) return true;
    __builtin_memcpy(reinterpret_cast<void*>(va), bytes + skip, len);
    auto* bdl = reinterpret_cast<HdaBdlEntry*>(va + len);
    bdl[0] = {pa, static_cast<uint32_t>(len), 1};
    hda_mb();

    const unsigned idx = (sd - h - 0x80) / 32;
    const uint32_t stream = 1u << idx, proc = 1u << 30, busy = 1u << 31;
    const uint32_t old_pp = r32(pp, 0), old_spb = r32(spb, 0), old_limit = r32(spb, 4 + 8 * idx);
    const auto cores = [dsp](uint32_t clear, uint32_t set) {
        w32(dsp, 4, (r32(dsp, 4) & ~clear) | set);
    };
    const auto power_down = [&]() {
        cores(0, 0x0f0f); // stall and reset all cores
        cores(0xf0000, 0);
        return wait_bits(ring, dsp, 4, 0xf000000, 0);
    };
    w32(pp, 0, old_pp | proc | stream);
    // HDA setup cleared No Snoop. The CNL firmware stream needs it enabled
    // and uses a separate write-combining DMA allocation for both data and BDL.
    const auto no_snoop = [&](bool enable) {
        constexpr uint32_t bit = 1u << 11;
        abi::PciCfgWrite w{enable ? bit : 0, bit};
        auto q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&w),
                               sizeof(w), abi::kDevMapPciCfgWrite, 223);
        q.aux[0] = abi::pci_encode_bdf(p.bus, p.slot, p.func);
        q.aux[1] = 0x78;
        return usr::ring_call(ring, q) == 0;
    };
    const auto boot = [&]() -> const char* {
        if (!no_snoop(true)) return "PCI setup";
        w32(sd, 0, kSdReset);
        if (!wait_bits(ring, sd, 0, kSdReset, kSdReset)) return "stream reset";
        w32(sd, 0, 0);
        if (!wait_bits(ring, sd, 0, kSdReset, 0)) return "stream setup";
        w8(sd, 3, 0x1c);
        w32(sd, 0, kSdTag);
        w16(sd, kSdFmt, 0x40);
        w32(sd, kSdCbl, len);
        w16(sd, kSdLvi, 0);
        w32(sd, kSdBdpl, pa + len);
        w32(sd, kSdBdpu, 0);
        w32(spb, 0, old_spb | stream);
        w32(spb, 4 + 8 * idx, len);
        if (!power_down()) return "power down";
        cores(0, 0xf0000);
        if (!wait_bits(ring, dsp, 4, 0xf000000, 0xf000000)) return "power up";
        for (unsigned i = 0; i < 3; ++i) {
            const unsigned ssc = 0x10004 + 4096 * i;
            w32(dsp, ssc, r32(dsp, ssc) | (3u << 24));
        }
        w32(dsp, 0xd0, busy | 0x01004000); // ROM purge, first output stream
        cores(1, 0);
        if (!wait_bits(ring, dsp, 4, 1, 0)) return "core reset";
        cores(256, 0);
        if (!wait_bits(ring, dsp, 0xd4, busy, busy)) return "ROM ack";
        w32(dsp, 0xd4, busy);
        cores(0xe0000, 0);
        w32(dsp, 0xe8, 3);
        w32(dsp, 8, 1);
        unsigned tries = 0;
        while (!wait_bits(ring, dsp, 0x80000, 0xffffff, 1))
            if (++tries == 4) return "ROM init";
        w32(sd, 0, kSdTag | kSdRun | 0x1c);
        for (unsigned i = 0; i < 20; ++i) {
            if (!wait_bits(ring, dsp, 0xc0, busy, busy)) continue;
            if (r32(dsp, 0xc0) == 0xf0000000 && r32(dsp, 0x81004) == 0x70000000) return nullptr;
            return "unexpected firmware message";
        }
        return "firmware timeout";
    };
    const char* error = boot();
    w32(sd, 0, 0);
    const bool stopped = wait_bits(ring, sd, 0, kSdRun, 0);
    const bool restored = no_snoop(false);
    bool ready = !error && stopped && restored;
    if (error) usr::KlogLine(ring).s("[mic] ").s(error).s(" ROM=").x(r32(dsp, 0x80000));
    if (ready) {
        w32(dsp, 0xc0, 0xf0000000);
        w32(dsp, 0xc4, busy);
        d->dsp = dsp;
        d->pp = pp;
        ready = sof_array(d, ring);
        if (ready) usr::KlogLine(ring).s("[mic] SOF IPC3 internal DMIC ready");
    }
    if (!ready) {
        d->dsp = 0;
        (void)power_down();
    }
    w32(spb, 4 + 8 * idx, old_limit);
    w32(spb, 0, old_spb);
    w32(pp, 0, ready ? old_pp | proc : old_pp);
    if (stopped) {
        w32(sd, kSdBdpl, 0);
        w32(sd, kSdBdpu, 0);
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, va, len + 4096, 0, 222));
    }
    return stopped && restored;
}
