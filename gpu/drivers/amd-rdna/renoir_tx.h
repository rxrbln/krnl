// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <stdint.h>

namespace fb::rdna {
// Execute the board firmware's PHY-A command, never the ASIC-init table.
// The only I/O available to it is the first transmitter and its clock.
// Tables with a different instruction stream require separate validation.
struct RenoirTx {
    uint8_t image[65536 + 1024]{};
    uint32_t length = 0, entry = 0, data = 0, step = 0, action = 0;
    uint32_t get(unsigned at, unsigned n) const {
        if (at > length || n > length-at) return 0;
        uint32_t v = 0;
        for (unsigned i=0; i<n; ++i) v |= uint32_t{image[at+i]} << (8*i);
        return v;
    }
    bool parse(uint32_t size) {
        entry = 0;
        if (size > sizeof(image) || size < 512) return false;
        length = size;
        if (get(0,4) != 0x54434656 || get(4,4) != size) return false;
        uint8_t sum = 0;
        for (unsigned i=0; i<size; ++i) sum += image[i];
        const auto off = get(52,4);
        if (sum || off > size-28 || get(off+12,4) != 0x16361002 || get(off+24,4) > size-off-28) return false;
        length = get(off+24,4);
        for (unsigned i=0; i<length; ++i) image[i] = image[i+off+28];
        const auto header = get(0x48,2);
        if (get(0,2)!=0xaa55 || get(header+4,4)!=0x4d4f5441) return false;
        const auto table = get(header+30,2);
        data = get(header+32,2);
        const auto cmd = get(table+4+2*77,2);
        if (!cmd || get(cmd,2)!=3455 || cmd+3455>length || !data) return false;
        uint32_t tag = 2166136261u;
        for (unsigned i=0;i<3455;++i) tag = (tag ^ image[cmd+i])*16777619u;
        if (tag!=0x1a233b87) return false;
        entry = cmd;
        return true;
    }

    template<class IO>
    bool run(IO& d, unsigned act, unsigned level=0) {
        if (!entry || (act!=7 && act!=15 && act!=10 && act!=11 && act!=1 && act!=9)) return false;
        action = act;
        uint32_t ps[4] = {0x02000000u | (act<<8) | ((level & 0x1b)<<16),27000,0x000e0101,0};
        uint32_t ws[73]{};
        bool eq=false, above=false, valid=true;
        unsigned pc=6, elapsed=0;
        auto next = [&](unsigned n) {
            if (pc+n>3455) { valid=false; return 0u; }
            unsigned v=get(entry+pc,n); pc+=n; return v;
        };
        auto allowed = [](unsigned r) {
            return r==0x160 || r==0x5d2d || r==0x5d2e || r==0x5de8 || r==0x5de9 ||
                   r==0x5dee || r==0x5df0 || r==0x5df1 || (r>=0x5df3 && r<=0x5df5) ||
                   r==0x5df7 || r==0x5dfd || r==0x5e00 || (r>=0x5e02 && r<=0x5e12);
        };
        auto read = [&](unsigned type,unsigned index) {
            if (type==0 && (allowed(index) || index==0x48 || index==0x5dfc)) return d.read(index);
            if (type==1 && index<4) return ps[index];
            if (type==2 && index<73) {
                if (index==0x44) return 1u << (ws[0x43]&31);
                return ws[index];
            }
            if (type==4 && ws[0x42]<=length && index+4<=length-ws[0x42]) return get(ws[0x42]+index,4);
            valid=false; return 0u;
        };
        for (unsigned ins=0;valid && ins<60000 && elapsed<100000;++ins) {
            step=pc;
            const unsigned op=next(1);
            if (op==91) return valid;
            if (op==55 || op==58) { if (next(2)) return false; continue; }
            if (op==102) {
                const auto id=next(1);
                ws[0x42]=id==255 ? entry : get(data+4+2*id,2);
                if (!ws[0x42]) return false;
                continue;
            }
            if (op==81) { unsigned us=next(1); elapsed+=us; d.delay(us); continue; }
            if (op>=67 && op<=73) {
                const bool take[]={true,eq,!eq&&!above,above,!above,eq||above,!eq};
                const auto target=next(2);
                if (take[op-67]) pc=target;
                continue;
            }
            const auto attr=next(1), a=(attr>>3)&7;
            const unsigned shift[]={0,0,8,16,0,8,16,24};
            const unsigned n=!a?4:a<4?2:1;
            const uint32_t mask=~0u >> (32-8*n);
            auto src=[&]() {
                const auto kind=attr&7;
                if (kind==5) return next(n);
                const auto index=next(kind==0 || kind==4 ? 2:1);
                return (read(kind,index)>>shift[a]) & mask;
            };
            if (op==66) {
                const auto value=src();
                while (valid && get(entry+pc,1)==99) {
                    ++pc;
                    const auto key=next(n), target=next(2);
                    if (key==value) { pc=target; break; }
                }
                continue;
            }
            unsigned base=0;
            constexpr unsigned groups[]={1,7,13,19,25,31,43,60,74,84,92,103};
            for (auto g:groups) if (op>=g && op<g+3) base=g;
            if (!base) return false;
            const unsigned kind=op-base;
            const unsigned idx=next(kind==0?2:1);
            const auto pos=base==84 || base==19 || base==25 ? shift[a] : !a?0:8*(attr>>6);
            uint32_t old=base==1 && n==4 ? 0 : read(kind,idx);
            auto val=(old>>pos)&mask;
            const auto keep=base==92?next(n):0;
            const auto rhs=base==84?0:base==19||base==25?next(1):src();
            if (!valid || ws[0x48]) return false;
            switch (base) {
            case 1: val=rhs; break;
            case 7: val&=rhs; break;
            case 13: val|=rhs; break;
            case 19: val<<=(rhs&31); break;
            case 25: val>>=(rhs&31); break;
            case 31: ws[0x40]=val*rhs; continue;
            case 43: val+=rhs; break;
            case 60: eq=val==rhs; above=val>rhs; continue;
            case 74: eq=!(val&rhs); continue;
            case 84: val=0; break;
            case 92: val=(val&keep)|rhs; break;
            case 103: val^=rhs; break;
            default: return false;
            }
            val=(old & ~(mask<<pos)) | ((val&mask)<<pos);
            if (!kind && allowed(idx)) d.write(idx,val);
            else if (kind==1 && idx<4) ps[idx]=val;
            else if (kind==2 && idx<73) ws[idx]=val;
            else return false;
        }
        return false;
    }
};
}
