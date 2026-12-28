#pragma once
// Decoder for strip replies sent as tokens (end word F1rr, see SPEC.md). Portable and
// incremental: bytes may arrive in pieces of any size, for example 2 KB DMA blocks.
//   00iiiiii n        n+1 pixels of table[i]
//   01nnnnnn lo hi    n+1 pixels of a new colour, which enters the table
//   10iiiiii          one pixel of table[i]
//   110nnnnn (lo hi)  n+1 pixels as they are, n<=30; each colour enters the table
//   11111111          nothing
// The payload ends when all pixels are there; a CRC-32 (zlib) over the six header bytes
// and every payload byte follows. Little-endian hosts only.
// The picture may be written in several windows (work bands): begin() names the first one and
// window() the next. Tokens are never split; the last token of a window may write up to
// window_slack bytes past its end, and window() moves those pixels to the next window.
#include <cstddef>
#include <cstdint>
#include <cstring>
namespace strip_rle {
constexpr std::size_t longest_token=63,window_slack=512; // slack: a run of 256 pixels that begins at the last one
inline unsigned slot(std::uint32_t c) {return (c^(c>>5)^(c>>10))&63;}
inline void fill(std::uint16_t *o,std::uint32_t c,std::uint32_t n) {
    if(reinterpret_cast<std::uintptr_t>(o)&2) {*o++=std::uint16_t(c);--n;}
    // o is a multiple of four from here on.
    typedef std::uint32_t __attribute__((may_alias)) word;
    auto *w=reinterpret_cast<word *>(o);const std::uint32_t cc=c|c<<16;
    for(;n>=16;n-=16,w+=8) {w[0]=cc;w[1]=cc;w[2]=cc;w[3]=cc;w[4]=cc;w[5]=cc;w[6]=cc;w[7]=cc;}
    for(;n>=2;n-=2)*w++=cc;
    if(n)*reinterpret_cast<std::uint16_t __attribute__((may_alias)) *>(w)=std::uint16_t(c);
}
// Crc is crc32_fast::update: (crc so far or 0, bytes, count) -> crc.
template<std::uint32_t (*Crc)(std::uint32_t,const std::uint8_t *,std::size_t)> class Decoder {
    std::uint16_t *out=nullptr,*edge=nullptr;std::uint32_t left=0,crc=0; // edge: end of the window
    std::uint16_t table[64];
    std::uint8_t carry[2*longest_token];unsigned carried=0; // a token cut off by the end of a piece
    std::uint8_t trailer[4];unsigned trailer_bytes=0;
    std::uint64_t consumed=0;bool bad=false;
    // Decodes tokens that begin before stop. Whole: every such token ends inside the piece;
    // otherwise decoding stops at a token that reaches past end. Either way it stops at the edge.
    template<bool Whole> const std::uint8_t *run(const std::uint8_t *p,const std::uint8_t *stop,const std::uint8_t *end) {
        auto *o=out;auto *const last=out+left,*const until=edge;
        while(p<stop && o<until) {
            const std::uint32_t t=*p;
            if(t>=0x80) {
                if(t<0xc0) {*o++=table[t-0x80];++p;continue;}
                if(t==0xff) {++p;continue;}
                if(t>=0xdf) {bad=true;break;}
                const std::uint32_t n=t-0xbf;
                if(!Whole && std::size_t(end-p)<1+2*n)break;
                if(n>std::size_t(last-o)) {bad=true;break;}
                ++p;
                for(auto *const stop_here=o+n;o!=stop_here;p+=2) {
                    const std::uint32_t c=p[0]|std::uint32_t(p[1])<<8;*o++=std::uint16_t(c);table[slot(c)]=std::uint16_t(c);
                }
                continue;
            }
            std::uint32_t c,n;
            if(t<0x40) {
                if(!Whole && end-p<2)break;
                n=p[1]+1u;c=table[t];p+=2;
            } else {
                if(!Whole && end-p<3)break;
                n=t-0x3f;c=p[1]|std::uint32_t(p[2])<<8;table[slot(c)]=std::uint16_t(c);p+=3;
            }
            if(n>std::size_t(last-o)) {bad=true;break;}
            fill(o,c,n);o+=n;
        }
        left=std::uint32_t(last-o);out=o;return p;
    }
    const std::uint8_t *tokens(const std::uint8_t *p,const std::uint8_t *stop,const std::uint8_t *end) {
        if(end-p>=std::ptrdiff_t(longest_token)) {
            const auto *const safe=end-(longest_token-1);
            p=run<true>(p,stop<safe?stop:safe,end);
            if(bad || full())return p;
        }
        return run<false>(p,stop,end);
    }
public:
    // header: the first six bytes of the reply header. pixels: rows*640, at pixel boundaries.
    // window: pixels that pixels_out has room for, plus window_slack bytes when it is not all of them.
    void begin(std::uint16_t *pixels_out,std::uint32_t pixels,const std::uint8_t *header,std::uint32_t window=UINT32_MAX) {
        out=pixels_out;edge=out+(window<pixels?window:pixels);left=pixels;crc=Crc(0,header,6);std::memset(table,0,sizeof(table));
        carried=0;trailer_bytes=0;consumed=0;bad=false;
    }
    // Every pixel of the window is written. Unless it was the last one, take() stops until window().
    bool full() const {return out>=edge;}
    // The next window: pixels long (256 or more, unless it is the last). The old one is still readable here.
    void window(std::uint16_t *next,std::uint32_t pixels) {
        const auto over=std::size_t(out-edge);
        std::memcpy(next,edge,over*2);out=next+over;edge=next+pixels;
    }
    // Every pixel and the CRC have arrived. Later bytes are ignored.
    bool complete() const {return trailer_bytes==4;}
    // The data cannot be a reply. Nothing more is decoded; the end of the reply is unknown.
    bool failed() const {return bad;}
    bool finished() const {return bad || complete();}
    bool verified() const {
        return complete() && !bad && crc==(trailer[0]|std::uint32_t(trailer[1])<<8|std::uint32_t(trailer[2])<<16|std::uint32_t(trailer[3])<<24);
    }
    std::uint32_t missing() const {return left;}
    // Bytes of the reply after its 8 byte header: tokens and CRC, once complete().
    std::uint64_t length() const {return consumed;}
    // Returns the bytes taken: all of them, unless the window filled up (or nothing more is wanted).
    std::size_t take(const std::uint8_t *p,std::size_t n) {
        const auto *const begin=p,*const end=p+n;
        if(finished() || (left && full()))return 0;
        if(left && carried) {
            // Finish the token that was cut off, in a buffer long enough for any token.
            const auto more=n<longest_token?n:longest_token;
            std::memcpy(carry+carried,p,more);
            const auto *q=tokens(carry,carry+carried,carry+carried+more);
            if(bad)return n;
            const auto used=std::size_t(q-carry);
            if(used<carried) {carried+=unsigned(more);return more;} // still not complete, all bytes are kept
            crc=Crc(crc,carry,used);consumed+=used;p+=used-carried;carried=0;
        }
        if(left && !full()) {
            const auto *q=tokens(p,end,end);
            if(bad)return n;
            const auto used=std::size_t(q-p);
            crc=Crc(crc,p,used);consumed+=used;p=q;
            if(left && !full()) {carried=unsigned(end-p);std::memcpy(carry,p,carried);return n;}
        }
        if(!left)for(;p<end && trailer_bytes<4;++consumed)trailer[trailer_bytes++]=*p++;
        return std::size_t(p-begin);
    }
};
}
