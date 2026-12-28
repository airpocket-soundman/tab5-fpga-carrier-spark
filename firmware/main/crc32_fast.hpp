#pragma once
// CRC-32 (zlib) eight bytes at a time. The 8 KiB table lives in internal RAM and is
// built once, before the first strip. Little-endian hosts only.
#include <cstddef>
#include <cstdint>
#include <cstring>
namespace crc32_fast {
inline std::uint32_t table[8][256];
inline void build() {
    if(table[0][1])return;
    for(unsigned i=0;i<256;++i) {std::uint32_t c=i;for(int k=0;k<8;++k)c=c&1?(c>>1)^0xedb88320u:c>>1;table[0][i]=c;}
    for(unsigned i=0;i<256;++i)for(unsigned t=1;t<8;++t)table[t][i]=(table[t-1][i]>>8)^table[0][table[t-1][i]&255];
}
// Same convention as zlib crc32() and esp_rom_crc32_le(): start with 0, chainable.
inline std::uint32_t update(std::uint32_t crc,const std::uint8_t *p,std::size_t n) {
    crc=~crc;
    for(;n && (reinterpret_cast<std::uintptr_t>(p)&3);--n)crc=(crc>>8)^table[0][(crc^*p++)&255];
    for(;n>=8;n-=8,p+=8) {
        std::uint32_t a,b;std::memcpy(&a,__builtin_assume_aligned(p,4),4);std::memcpy(&b,__builtin_assume_aligned(p+4,4),4);a^=crc;
        crc=table[7][a&255]^table[6][a>>8&255]^table[5][a>>16&255]^table[4][a>>24]^
            table[3][b&255]^table[2][b>>8&255]^table[1][b>>16&255]^table[0][b>>24];
    }
    for(;n;--n)crc=(crc>>8)^table[0][(crc^*p++)&255];
    return ~crc;
}
// Sums and spreads every byte to a pair (byte, 0), the layout of dma_tx_pack.hpp: one pass over
// a source in slow memory instead of two. p and out are multiples of 4.
inline std::uint32_t spread(std::uint32_t crc,std::uint8_t *out,const std::uint8_t *p,std::size_t n) {
    crc=~crc;
    const auto store=[&](std::uint32_t v) {
        const std::uint32_t pair[2]={(v&0xffu)|(v&0xff00u)<<8,(v>>16&0xffu)|(v>>8&0xff0000u)};
        std::memcpy(__builtin_assume_aligned(out,4),pair,8);out+=8;
    };
    for(;n>=8;n-=8,p+=8) {
        std::uint32_t a,b;std::memcpy(&a,__builtin_assume_aligned(p,4),4);std::memcpy(&b,__builtin_assume_aligned(p+4,4),4);
        store(a);store(b);a^=crc;
        crc=table[7][a&255]^table[6][a>>8&255]^table[5][a>>16&255]^table[4][a>>24]^
            table[3][b&255]^table[2][b>>8&255]^table[1][b>>16&255]^table[0][b>>24];
    }
    for(;n;--n) {const auto v=*p++;*out++=v;*out++=0;crc=(crc>>8)^table[0][(crc^v)&255];}
    return ~crc;
}
// Copies and sums in one pass, so that each source word is loaded once and the destination
// is written with aligned words whatever the alignment of the source.
inline std::uint32_t copy(std::uint32_t crc,std::uint8_t *out,const std::uint8_t *p,std::size_t n) {
    crc=~crc;
    const auto single=[&]{const auto v=*p++;*out++=v;crc=(crc>>8)^table[0][(crc^v)&255];--n;};
    while(n && (reinterpret_cast<std::uintptr_t>(out)&3))single();
    const unsigned skew=reinterpret_cast<std::uintptr_t>(p)&3;
    // The funnel reads up to the end of the aligned word that holds the last source byte.
    if(n>=16) {
        const auto load=[](const std::uint8_t *at) {std::uint32_t v;std::memcpy(&v,__builtin_assume_aligned(at,4),4);return v;};
        const auto store=[](std::uint8_t *at,std::uint32_t v) {std::memcpy(__builtin_assume_aligned(at,4),&v,4);};
        const auto *words=p-skew;const unsigned down=skew*8,up=32-down;
        std::uint32_t held=load(words);words+=4;
        for(;n>=12;n-=8,p+=8,out+=8,words+=8) {
            std::uint32_t a,b;
            if(skew) {const auto next=load(words),after=load(words+4);a=held>>down|next<<up;b=next>>down|after<<up;held=after;}
            else {a=held;b=load(words);held=load(words+4);}
            store(out,a);store(out+4,b);a^=crc;
            crc=table[7][a&255]^table[6][a>>8&255]^table[5][a>>16&255]^table[4][a>>24]^
                table[3][b&255]^table[2][b>>8&255]^table[1][b>>16&255]^table[0][b>>24];
        }
    }
    while(n)single();
    return ~crc;
}
}
