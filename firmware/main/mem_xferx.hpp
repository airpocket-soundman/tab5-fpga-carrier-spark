#pragma once
// MEMV1 long-frame bridge helpers (pure C++17, no ESP-IDF): hex codec, request guard, staging buffer,
// plain-status response detection. Host-native tested by tools/test_mem_xferx.cpp.
#include <cstddef>
#include <cstdint>
#include <cstring>
#include "dock_rx_clock_plan.hpp"
#include "../bringup/tab5/main/link_protocol.h"
namespace mem_xferx {
// Largest MEMV1 frame: RD reply 10+4096, tagged +8; WR request 18+4096. 4224 leaves room for a partial WR + CANCEL.
constexpr unsigned MAX_REQUEST=4224,MAX_RESPONSE=4224,MAX_PUT_BYTES=400,MAX_GET_BYTES=512,INLINE_BYTES=256;
inline int hex_value(char c) {
    if(c>='0'&&c<='9')return c-'0';
    if(c>='a'&&c<='f')return c-'a'+10;
    if(c>='A'&&c<='F')return c-'A'+10;
    return -1;
}
// Strict: even length, hex digits only, n<=cap. Returns false (n untouched) otherwise.
inline bool hex_decode(const char *s,uint8_t *out,size_t cap,size_t &n) {
    size_t len=std::strlen(s);
    if(len&1||len/2>cap)return false;
    for(size_t i=0;i<len;i+=2){const int h=hex_value(s[i]),l=hex_value(s[i+1]);if(h<0||l<0)return false;out[i/2]=uint8_t(h<<4|l);}
    n=len/2;return true;
}
inline void hex_encode(const uint8_t *d,size_t n,char *out) {
    static const char digits[]="0123456789abcdef";
    for(size_t i=0;i<n;i++){out[2*i]=digits[d[i]>>4];out[2*i+1]=digits[d[i]&15];}
    out[2*n]=0;
}
// nullptr when the first frame is a CRC-valid MEMV1 (0x60..0x67, tagged or not) request header, else the reason.
inline const char *validate_request(const uint8_t *q,size_t n) {
    if(n<8)return "xferx_request_too_short";
    if(n>MAX_REQUEST)return "xferx_request_too_long";
    const uint16_t crc=link_crc16(q,6);
    if(q[0]!=0xa5||q[3]!=2||q[6]!=uint8_t(crc)||q[7]!=uint8_t(crc>>8))return "xferx_request_header";
    const unsigned op=q[1]&0x7f;
    if(op<0x60||op>0x67)return "xferx_opcode_not_memv1";
    return nullptr;
}
// True when r holds a complete plain 8-byte reply with a nonzero status (optionally behind the 8x c3 prefix).
// Per the MEMV1 spec every nonzero status is a plain 8-byte frame, so the device sends nothing more.
inline bool status_only(const uint8_t *r,unsigned received) {
    const unsigned off=(received>=1&&r[0]==0xc3)?8:0;
    if(received!=off+8)return false;
    const uint8_t *h=r+off;const uint16_t crc=link_crc16(h,6);
    return h[0]==0x5a&&h[3]==2&&h[6]==uint8_t(crc)&&h[7]==uint8_t(crc>>8)&&h[1]!=0;
}
// ---- PARLIO+DMA (opt-in) helpers -------------------------------------------------------------------------------
// The DMA path always sends TAGGED requests (opcode bit7), so the device prepends 8 x c3 to its reply. The capture is
// exactly body+16 bytes: the 8 prefix bytes plus 8 bytes of margin for the receiver start-up. The reply header is
// searched at offsets 0..16 (same rule as link_sync_unwrap for GFX); the prefix bytes before it are not data.
constexpr unsigned DMA_CAPTURE_MARGIN=16,DMA_MARGIN_MAX=64,DMA_MAX_CAPTURE=4352,DMA_MAX_BODY=4224; // margin default 16 (8 prefix + 8 slack), diagnostic up to 64
static_assert(DMA_MAX_BODY+DMA_MARGIN_MAX<=DMA_MAX_CAPTURE,"capture buffer holds the largest body with the largest margin");
constexpr unsigned DMA_GUARD_DEFAULT_US=200;
constexpr bool dma_guard_valid(unsigned us){return us>=2&&us<=2000;}
constexpr bool dma_hz_valid(uint32_t hz){return hz==500000||hz==1000000||hz==2000000||hz==5000000;}
// MEM-only higher TX rates are explicit experimental split-rate requests.
constexpr bool dma_tx_hz_valid(uint32_t hz){return dma_hz_valid(hz)||hz==8000000||hz==10000000;}
constexpr bool dma_rx_hz_valid(uint32_t hz){return dma_hz_valid(hz)||hz==8000000||hz==10000000||hz==16000000||hz==20000000||dock_dma_clock::mem_experimental_divider(hz)!=0;}
inline bool tagged(const uint8_t *q){return q[1]&0x80;}
// IEEE CRC32 used only to qualify the optional WR+CANCEL diagnostic burst.
inline uint32_t payload_crc32(const uint8_t *p,unsigned n) {
    uint32_t c=0xffffffffu;
    for(unsigned i=0;i<n;i++) {
        c^=p[i];
        for(unsigned b=0;b<8;b++)c=(c>>1)^(0xedb88320u&uint32_t(0-int(c&1)));
    }
    return c^0xffffffffu;
}
// Only a complete WR followed by one valid CANCEL can produce a second response sequence.
// Do not scan arbitrary payload bytes for a5/67: they may be ordinary data.
inline const uint8_t *appended_cancel(const uint8_t *q,unsigned n) {
    if(n<42||validate_request(q,n)||(q[1]&0x7f)!=0x63)return nullptr;
    const unsigned beats=q[4]|unsigned(q[5])<<8;
    if(!beats||beats>256)return nullptr;
    const unsigned wr_len=18+16*beats;
    if(n!=wr_len+8)return nullptr;
    const uint8_t *c=q+wr_len;
    if(validate_request(c,8)||(c[1]&0x7f)!=0x67||tagged(c)!=tagged(q)||c[2]==q[2]||c[4]||c[5])return nullptr;
    const uint16_t trailer=link_crc16_extend(link_crc16(q,6),q+8,wr_len-10);
    if(q[wr_len-2]!=uint8_t(trailer)||q[wr_len-1]!=uint8_t(trailer>>8))return nullptr;
    const uint32_t expected=uint32_t(q[12])|uint32_t(q[13])<<8|uint32_t(q[14])<<16|uint32_t(q[15])<<24;
    if(payload_crc32(q+16,16*beats)!=expected)return nullptr;
    return c;
}
// nullptr when the capture holds exactly one CRC-valid reply header (0x5a, request seq or appended CANCEL seq, version 2) at offsets
// 0..16. offset is its position; status_only is true for a nonzero status (plain 8-byte reply). raw_len must be body+16.
inline const char *dma_unwrap(const uint8_t *raw,unsigned raw_len,const uint8_t *q,unsigned body_len,unsigned &offset,bool &status_only,unsigned margin=DMA_CAPTURE_MARGIN,unsigned request_len=8) {
    if(body_len<8||body_len>DMA_MAX_BODY||margin<DMA_CAPTURE_MARGIN||margin>DMA_MARGIN_MAX||raw_len!=body_len+margin)return "xferx_dma_bad_length";
    const uint8_t *cancel=body_len==8?appended_cancel(q,request_len):nullptr;
    unsigned hits=0,at=0;
    for(unsigned i=0;i<=margin;i++) { // header offset 0..margin
        const uint8_t *h=raw+i;
        if(h[0]!=0x5a||(h[2]!=q[2]&&(!cancel||h[2]!=cancel[2]))||h[3]!=2)continue;
        const uint16_t crc=link_crc16(h,6);
        if(h[6]!=uint8_t(crc)||h[7]!=uint8_t(crc>>8))continue;
        if(++hits==1)at=i;
    }
    if(!hits)return "xferx_dma_no_sync";
    if(hits>1)return "xferx_dma_sync_not_unique";
    offset=at;status_only=raw[at+1]!=0;return nullptr;
}
// Request staging for requests longer than one USB-API line (1024 bytes). Contiguous puts only; offset 0 restarts.
struct Stage {
    uint8_t data[MAX_REQUEST];size_t length=0;
    const char *put(size_t offset,const uint8_t *d,size_t n) {
        if(offset==0)length=0;
        if(offset!=length)return "xferx_put_offset_not_contiguous";
        if(n==0||n>MAX_PUT_BYTES)return "xferx_put_size";
        if(length+n>MAX_REQUEST)return "xferx_request_too_long";
        std::memcpy(data+length,d,n);length+=n;return nullptr;
    }
    void clear(){length=0;}
};
}
