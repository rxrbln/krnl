// SPDX-License-Identifier: GPL-2.0-only
// DCN 2.1 firmware single-pipe eDP path. All offsets are dwords.
// Keep the panel's firmware link rate, lane count and power delays.
#pragma once
#include "drivers/amd-rdna/renoir_tx.h"
#include "common/shm_map.h"
namespace fb::rdna {
struct RenoirPanel {
    static constexpr uint32_t dc = 0x34c0, aux = dc + 0x1f50, dp = dc + 0x2100;
    static constexpr uint32_t power = dc + 0x2883;
    struct Field { uint32_t reg, mask = ~0u, value = 0; };
    Field clocks[6] = {{0x4f8f,3}, {0x159}, {0x176,3}, {dc+0x5f4,0x11111}, {dc+0xcc5,0x155510}, {dc+0x188c,17}};
    Field phy[7] = {{0x552b,0x3ff}, {0x160,0x711}, {dc+0x2068,0x10777}, {dc+0x20af,0x70077f07},
                    {dc+0x20e1,0x10f}, {dc+0x20b0,1}, {dp+11,3}};
    // Clock, format, scaler and blend configuration. No interrupts,
    // status, cursor memory, address registers or test-pattern controls.
    static constexpr unsigned path[] = {
        0x5e6,0x5ee,0x5f1,0x5f2,0x61a,0x62d,0x62e,0x62f,0x630,
        0x646,0x647,0x648,0x649,0x64a,0x64b,0x64c,0x64d,0x64e,0x64f,0x650,
        0x651,0x652,0x653,0x654,0x655,0x656,0x657,0x658,0x659,0x65a,
        0x65b,0x65c,0x65d,0x65f,0x660,
        0xccf,0xcd0,0xcec,0xced,0xcee,0xcf1,0xcf2,0xcf5,0xcf6,
        0xcef,0xcfb,0xcfd,0xd00,0xd01,0xd02,0xd03,0xd04,0xd05,0xd06,0xd1a,0x1274,0x1272,0x1271,0x1273,0x1385,
        0x1841,0x1854,0x1856,0x1b87,0x1b88,0x1b89
    };
    static constexpr unsigned stream[] = {0x2109,0x210a,0x210e,0x2111,0x2112,0x2110,0x2113,
                                           0x214c,0x214d,0x214e,0x214f};
    uint32_t pipe[sizeof(path)/sizeof(unsigned)]{}, video[sizeof(stream)/sizeof(unsigned)]{};
    uint32_t delays[3]{}, pwm[3]{}, ctl = 0, link = 0, scrambler = 0, auxctl = 0;
    uint32_t auxphy[4]{}, caps = 0, extra = 0, reply = 0, status = 0, lanes = 0, stage = 0, sink = 0;
    uint8_t config[7]{}, edp = 0, rate = 0;
    bool active = false, known = false;
    RenoirTx tx;
    uint32_t pad=0, auxpad=0, hpd=0, pll[10]{}, read_size=0;
    uint32_t vtg=0, timer=0, dclk=0, pclk=0, actual[2]{}, dphy=0, feedback=0;
    uint32_t marks[4][4]{};
    static constexpr unsigned wm[]={0,2,3,4};
    bool clock(Device& d, unsigned id, unsigned requested, unsigned& result) {
        // MP1's display mailbox is separate from the graphics mailbox.
        if (requested<1000 || requested>12000 || !d.wait(0x1629b,~0u,1,50000)) return false;
        d.write(0x1629b,0);
        d.write(0x16293,(requested+9)/10);
        d.write(0x16283,id);
        if (!d.wait(0x1629b,~0u,1,50000)) return false;
        result=d.read(0x16293);
        return result*10 >= requested;
    }

    void load(Device& d) {
        if (tx.entry) return;
        int fd=usr::p9_open(*d.ring,"/dev/acpi/tables/VFCT",abi::kOpenRead);
        if (fd<0) return;
        usr::SharedPage page(*d.ring);
        read_size=0;
        while (read_size<sizeof(tx.image)) {
            int n=page.read(fd,read_size);
            if (n<=0 || static_cast<unsigned>(n)>sizeof(tx.image)-read_size) break;
            __builtin_memcpy(tx.image+read_size,page.data(),n);
            read_size+=n;
        }
        usr::close(*d.ring,fd);
        tx.parse(read_size);
    }

    bool transmitter(Device& d) {
        // PHY A, two lanes, HBR. Never substitute settings for another link.
        if (!tx.entry || !known || config[0]!=10 || lanes!=2 || config[3]!=config[4]) return false;
        stage=10;
        if (!tx.run(d,7) || !tx.run(d,15) || !tx.run(d,10) || !tx.run(d,11,config[3])) return false;
        // Restore only PLL fields programmed by SetPixelClock, before
        // enabling lanes. Preserve the PHY's fresh trim and lock status.
        stage=11;
        set(d,0x5e0f,0x003c0000,pll[8]);
        set(d,0x5e10,0xfffc0000,pll[9]);
        set(d,0x5e0b,0x0070fff0,pll[4]);
        set(d,0x5e0c,0x174,pll[5]);
        set(d,0x5e0d,0x1ff00000,pll[6]);
        set(d,0x5e0e,0x11000000,pll[7]);
        for (unsigned i=0; i<3; ++i) d.write(0x5e07+i,pll[i]);
        set(d,0x5e0a,0xffff,pll[3]);
        if (!tx.run(d,1) || (d.read(0x5df7)&255) || !d.wait(0x5e0c,128,128,50000)) return false;
        stage=12;
        d.delay(5);
        for (auto f : phy) set(d,f.reg,f.mask,f.value);
        d.delay(10);
        return tx.run(d,9) && d.wait(dc+0x20b0,0x101,0x101,50000);
    }

    static void set(Device& d, uint32_t reg, uint32_t mask, uint32_t value) {
        const auto old = d.read(reg);
        if ((old ^ value) & mask) d.write(reg, (old & ~mask) | (value & mask));
    }

    // Native AUX only. Always release firmware arbitration, even on timeout.
    bool xfer(Device& d, bool write, uint32_t address, uint8_t* data, unsigned n) {
        if (!n || n > 16) return false;
        set(d, aux, 1, 1);
        d.write(aux+2, d.read(aux+2) | 0x10000);
        bool ok = d.wait(aux+2, 12, 4, 3000);
        if (ok) {
            d.write(aux+3, d.read(aux+3) | 2);
            ok = d.wait(aux+4, 1, 0, 1000);
        }
        if (ok) {
            uint32_t size = (4 + (write ? n : 0)) << 16;
            d.write(aux+1, size);
            // Drain posted writes between consecutive accesses to the same FIFO.
            (void)d.read(aux+6);
            d.write(aux+6, 0x80000000u | ((write ? 0x80u : 0x90u) << 8));
            (void)d.read(aux+1);
            d.write(aux+6, address & 0xff00);
            (void)d.read(aux+1);
            d.write(aux+6, (address & 255) << 8);
            (void)d.read(aux+1);
            d.write(aux+6, (n-1) << 8);
            if (write) for (unsigned i=0; i<n; ++i) {
                (void)d.read(aux+1);
                d.write(aux+6, uint32_t{data[i]} << 8);
            }
            d.write(aux+1, d.read(aux+1) | 1);
            d.delay(500);
            ok = d.wait(aux+4, 1, 1, 5000);
            status = d.read(aux+4);
            ok = ok && !(status & 0xdef780) && ((status >> 24) & 31) == (write ? 1 : n+1);
            if (ok) {
                d.write(aux+6, 0x80000001);
                reply = (d.read(aux+6) >> 8) & 255;
                ok = ok && !(reply & 0xf0);
                if (ok && !write) for (unsigned i=0; i<n; ++i) {
                    data[i] = static_cast<uint8_t>(d.read(aux+6) >> 8);
                }
            }
        }
        d.write(aux+2, (d.read(aux+2) & 3) | 0x20000);
        set(d,aux,0x100,auxctl);
        return ok;
    }

    bool read_bytes(Device& d, uint32_t addr, uint8_t* data, unsigned n) {
        for (unsigned i=0; i<n; ++i) {
            bool ok = false;
            for (unsigned j=0; j<3 && !ok; ++j) {
                ok = xfer(d,false,addr+i,data+i,1);
                if (!ok) d.delay(500);
            }
            if (!ok) return false;
        }
        return true;
    }

    void save(Device& d) {
        ctl = d.read(power);
        active = !d.dcn.pipe && (ctl & 17) == 17 && (d.read(dp+12) & 0x10001) == 0x10001 &&
                 (d.read(dc+0x1271) & 15) == 0 && !(d.read(dc+0x2068) & 7);
        if (!active) return;
        load(d);
        dclk=d.read(0x16e8a);
        pclk=d.read(0x16e8b);
        vtg=d.read(0x39e8);
        timer=d.read(0x39df);
        dphy=d.read(dp+15);
        for (unsigned j=0; j<4; ++j) for(unsigned k=0; k<4; ++k)
            marks[j][k]=d.read(0x39c9+5*j+wm[k]);
        pad=d.read(dc+0x28d0);
        auxpad=d.read(dc+0x28ff);
        hpd=d.read(dc+0x1f1e);
        for (unsigned j=0; j<10; ++j) pll[j]=d.read(0x5e07+j);
        for (auto& f : clocks) f.value = d.read(f.reg);
        for (auto& f : phy) f.value = d.read(f.reg);
        unsigned i = 0;
        for (auto r : path) pipe[i++] = d.read(dc+r);
        i = 0;
        for (auto r : stream) video[i++] = d.read(dc+r);
        for (i=0; i<3; ++i) {
            delays[i] = d.read(power+2+i);
            pwm[i] = d.read(power+5+i);
        }
        auxctl = d.read(aux);
        for (unsigned i=0; i<4; ++i) auxphy[i]=d.read(aux+8+i);
        set(d,aux,16,16);
        d.wait(aux,32,32,1000);
        set(d,aux,16,0);
        d.wait(aux,32,0,1000);
        link = d.read(dp+8);
        scrambler = d.read(dp+0x1e);
        uint8_t rev[3]{};
        read_bytes(d,0,rev,3);
        caps = (uint32_t{rev[0]}<<16) | (uint32_t{rev[1]}<<8) | rev[2];
        known = read_bytes(d,0x100,config,7);
        extra = config[2] | (uint32_t{config[3]} << 8) | (uint32_t{config[4]}<<16);
        lanes = config[1] & 31;
        known = known && rev[0] >= 0x10 && rev[0] <= 0x14 && config[0] <= rev[1] && (rev[2]&31) >= lanes && (lanes == 1 || lanes == 2 || lanes == 4) && lanes == (d.read(dp+11)&3)+1;
        if (known && !config[0]) known = xfer(d,false,0x115,&rate,1);
        if (known) known = xfer(d,false,0x10a,&edp,1);
    }

    void prepare(Device& d) {
        if (!active) return;
        stage = 1;
        clock(d,4,dclk,actual[0]);
        clock(d,7,pclk,actual[1]);
        set(d,0x132,1,0);
        set(d,0x39df,0x100f,timer);
        set(d,0x39c8,3,2);
        for (unsigned j=0; j<4; ++j) for(unsigned k=0; k<4; ++k)
            d.write(0x39c9+5*j+wm[k],marks[j][k]);
        set(d,0x39dd,0x100,0x100);
        set(d,0x501b,0x10000,0x10000);
        d.write(0x39e8,vtg);
        for (unsigned i=0; i<3; ++i) d.write(power+2+i,delays[i]);
        set(d,power,0x713,ctl);
        set(d,dc+0x28d0,0x511111,pad);
        set(d,dc+0x28ff,0x800e00,auxpad);
        set(d,dc+0x1f1e,0x10000000,hpd);
        set(d,aux,0x1750101,auxctl);
        for (unsigned i=0; i<4; ++i) d.write(aux+8+i,auxphy[i]);
        set(d,aux,16,16);
        d.wait(aux,32,32,1000);
        set(d,aux,16,0);
        d.wait(aux,32,0,1000);
        for (auto f : clocks) set(d,f.reg,f.mask,f.value);
        unsigned i = 0;
        for (auto r : path) d.write(dc+r,pipe[i++]);
    }

    bool train(Device& d) {
        uint8_t on = 1;
        bool awake = false;
        for (unsigned i=0; i<15 && !awake; ++i) {
            d.delay(10000);
            awake = xfer(d,true,0x600,&on,1);
        }
        if (!awake) return false;
        d.delay(2000);
        if (!xfer(d,true,0x100,config,2) || (!config[0] && !xfer(d,true,0x115,&rate,1)) ||
            !xfer(d,true,0x10a,&edp,1)) return false;
        // Use only the link settings the panel accepted from firmware.
        uint8_t pattern[5] = {};
        for (unsigned i=0; i<lanes; ++i) pattern[i+1] = config[i+3];
        bool good = false;
        for (unsigned phase=0; phase<2; ++phase) {
            stage = 4+phase;
            d.write(dp+0x18,phase);
            set(d,dp+8,16,0);
            set(d,dp+0x17,0x10000,0);
            set(d,dp+0x1d,1,0);
            set(d,dp+0x1e,1,1);
            pattern[0] = static_cast<uint8_t>(0x21+phase);
            good = false;
            if (!xfer(d,true,0x102,pattern,lanes+1)) break;
            for (unsigned retry=0; retry<5; ++retry) {
                d.delay(4000);
                uint8_t result[6]{};
                if (!xfer(d,false,0x202,result,6)) continue;
                feedback=result[4];
                sink = result[0] | (uint32_t{result[1]} << 8) | (uint32_t{result[2]} << 16);
                good = !phase || (result[2]&1);
                unsigned mask = phase ? 7 : 1;
                for (unsigned i=0; i<lanes; ++i) good &= ((sink >> (4*i)) & mask) == mask;
                if (good) break;
                const unsigned adjust=feedback&15;
                const unsigned level=(adjust&3) | ((adjust&12)<<1);
                if ((feedback>>4)==adjust && level!=pattern[1] && (level&3)+(level>>3)<=3) {
                    if (!tx.run(d,11,level)) break;
                    pattern[1]=pattern[2]=static_cast<uint8_t>(level);
                    if (!xfer(d,true,0x103,pattern+1,2)) break;
                }
            }
            if (!good) break;
        }
        uint8_t end = 0;
        return xfer(d,true,0x102,&end,1) && good;
    }

    bool start(Device& d) {
        if (!active) return true;
        stage = 2;
        if (!d.wait(power+1,2,2,250000)) return false;
        d.delay(20000);
        if (!transmitter(d)) return false;
        if (!tx.run(d,11,config[3])) return false;
        stage = 3;
        d.write(dp+15,dphy);
        set(d,dp+8,0x20010,link & ~16u);
        const bool trained = known && train(d);
        set(d,dp+0x1e,0x103ff11,scrambler);
        if (!trained) return false;
        stage = 6;
        set(d,dp+8,0x20010,link);
        unsigned i = 0;
        for (auto r : stream) d.write(dc+r,video[i++]);
        set(d,dp+13,1,1);
        d.delay(100);
        set(d,dp+13,1,0);
        set(d,dp+12,0x301,0x201);
        if (!d.wait(dp+12,0x10000,0x10000,100000)) return false;
        stage = 7;
        d.write(power+7,pwm[2]);
        d.write(power+6,pwm[1]);
        d.write(power+5,pwm[0]);
        return d.wait(power+1,0x1f,0x1f,300000);
    }
};
} // namespace fb::rdna
