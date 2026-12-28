#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
namespace dma_tx_pack {
// Largest GFX request: 8-byte header, 3072 list words and a CRC-32 (strip_list.hpp).
constexpr std::size_t max_bytes=6156,capacity=12416;
// MEM probe one-shot TX: one whole MEMV1 request (<=4224 bytes = 8448 payload bytes, 128-aligned) in a single transfer.
constexpr std::size_t mem_max_bytes=4224,mem_capacity=8448;
inline bool pack(const std::uint8_t *source,std::size_t n,std::uint8_t *dest,std::size_t available,std::size_t limit=max_bytes) {
    if(!source || !dest || n<8 || n>limit || available<n*2)return false;
    for(std::size_t i=0;i<n;i++){dest[2*i]=source[i];dest[2*i+1]=0;}
    return true;
}
// Opt-in equivalent layout. Bytewise pack remains the baseline and fallback.
// memcpy keeps object lifetime/strict aliasing valid; assume_aligned is used only
// after actual pointer checks. Unknown endian/compiler, unaligned and overlapping
// buffers retain the reference path. The output is always source byte, zero byte.
inline bool pack_optimized(const std::uint8_t *source,std::size_t n,std::uint8_t *dest,std::size_t available,std::size_t limit=max_bytes,bool *used_optimized=nullptr) {
    if(used_optimized)*used_optimized=false;
    if(!source || !dest || n<8 || n>limit || n>available/2)return false;
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__) && (defined(__GNUC__) || defined(__clang__))
    const auto src_address=reinterpret_cast<std::uintptr_t>(source);
    const auto dst_address=reinterpret_cast<std::uintptr_t>(dest);
    const bool overlap=dst_address>=src_address ? dst_address-src_address<n : src_address-dst_address<2*n;
    if(((src_address|dst_address)&3u)==0 && !overlap) {
        if(used_optimized)*used_optimized=true;
        const auto *input=static_cast<const std::uint8_t *>(__builtin_assume_aligned(source,4));
        auto *output=static_cast<std::uint8_t *>(__builtin_assume_aligned(dest,4));
        std::size_t i=0;
        for(;i+4<=n;i+=4) {
            std::uint32_t bytes;
            std::memcpy(&bytes,input+i,sizeof(bytes));
            const std::uint32_t lo=(bytes&0xffu)|((bytes&0xff00u)<<8);
            const std::uint32_t hi=((bytes>>16)&0xffu)|((bytes>>8)&0xff0000u);
            std::memcpy(output+2*i,&lo,sizeof(lo));
            std::memcpy(output+2*i+4,&hi,sizeof(hi));
        }
        for(;i<n;i++){output[2*i]=input[i];output[2*i+1]=0;}
        return true;
    }
#endif
    return pack(source,n,dest,available,limit);
}
}
