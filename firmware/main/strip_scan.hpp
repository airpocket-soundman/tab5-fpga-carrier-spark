#pragma once
// Receives a compact strip reply (strip_rle.hpp) without expanding it: keeps the tokens, finds
// their end and checks the CRC. The link is free as soon as the bytes are in; any core can
// expand the kept tokens later. Accepts and refuses exactly the replies that Decoder does.
#include "strip_rle.hpp"
namespace strip_rle {
// Every token of the largest strip (640x32 single colours), with room for idle bytes.
constexpr std::size_t scan_bytes=44*1024;
// What a token is worth, for a scan without a branch for each kind: bits 0-7 its pixels, 8-15 its
// bytes (0: impossible), 16-31 all ones when the next byte plus one are its pixels.
struct TokenTable {
    std::uint32_t of[256]{};
    constexpr TokenTable() {
        for(unsigned t=0;t<256;++t)
            of[t]=t<0x40?0xffff0000u|2u<<8:t<0x80?3u<<8|(t-0x3f):t<0xc0?1u<<8|1u:t==0xff?1u<<8:t>=0xdf?0u:(1+2*(t-0xbf))<<8|(t-0xbf);
    }
};
constexpr std::size_t scan_token_bytes=63;
inline TokenTable token_table; // not const: it belongs in internal RAM, like the CRC table
// Copy is crc32_fast::copy: (crc so far, out, bytes, count) -> crc.
template<std::uint32_t (*Crc)(std::uint32_t,const std::uint8_t *,std::size_t),
         std::uint32_t (*Copy)(std::uint32_t,std::uint8_t *,const std::uint8_t *,std::size_t)> class Scanner {
    std::uint8_t *out=nullptr;std::size_t room=0,kept=0;
    std::uint32_t left=0,crc=0;unsigned skip=0;bool run=false,bad=false; // skip: colour bytes still to pass
    std::uint8_t trailer[4]{};unsigned trailer_bytes=0;
    bool pixels(std::uint32_t n) {if(n>left)return false;left-=n;return true;}
    bool tokens_end() const {return !left && !skip;}
public:
    void begin(std::uint8_t *raw,std::size_t capacity,std::uint32_t count,const std::uint8_t *header) {
        out=raw;room=capacity;kept=0;left=count;crc=Crc(0,header,6);skip=0;run=bad=false;trailer_bytes=0;
    }
    bool complete() const {return trailer_bytes==4;}
    bool failed() const {return bad;}
    bool finished() const {return bad || complete();}
    bool verified() const {
        return complete() && !bad && crc==(trailer[0]|std::uint32_t(trailer[1])<<8|std::uint32_t(trailer[2])<<16|std::uint32_t(trailer[3])<<24);
    }
    std::uint32_t missing() const {return left;}
    std::size_t tokens() const {return kept;}                         // bytes in raw
    std::uint64_t length() const {return kept+trailer_bytes;}
    std::size_t take(const std::uint8_t *p,std::size_t n) {
        if(finished())return 0;
        const auto *const begin=p,*const end=p+n;
        if(!tokens_end()) {
            const auto *q=p;
            while(q<end) {
                if(!skip && !run && std::size_t(end-q)>scan_token_bytes) {
                    // Whole tokens; what is left of the block goes byte by byte.
                    const auto *const safe=end-scan_token_bytes;std::uint32_t rest=left;bool good=true;
                    while(rest && q<safe) {
                        const std::uint32_t t=token_table.of[*q],n=(t&255)+((q[1]+1u)&t>>16),size=t>>8&255;
                        if(!size || n>rest) {good=false;break;}
                        rest-=n;q+=size;
                    }
                    left=rest;if(!good) {bad=true;return n;}
                    if(tokens_end())break;
                    if(q>=safe)goto slow; // fewer bytes than the longest token
                    continue;
                }
            slow:
                if(skip) {const auto step=std::size_t(end-q)<skip?unsigned(end-q):skip;q+=step;skip-=step;if(tokens_end())break;continue;}
                const std::uint32_t t=*q++;bool good=true;
                if(run) {run=false;good=pixels(t+1);}
                else if(t<0x40)run=true;
                else if(t<0x80) {good=pixels(t-0x3f);skip=2;}
                else if(t<0xc0)good=pixels(1);
                else if(t==0xff)continue;
                else if(t>=0xdf)good=false;
                else {good=pixels(t-0xbf);skip=2*(t-0xbf);}
                if(!good) {bad=true;return n;}
                if(tokens_end())break;
            }
            const auto used=std::size_t(q-p);
            if(used>room-kept) {bad=true;return n;}
            crc=Copy(crc,out+kept,p,used);kept+=used;p=q;
        }
        if(tokens_end())for(;p<end && trailer_bytes<4;)trailer[trailer_bytes++]=*p++;
        return std::size_t(p-begin);
    }
};
inline std::uint32_t no_crc(std::uint32_t,const std::uint8_t *,std::size_t) {return 0;}
// Expands kept tokens. False only if they are not count pixels, which a verified scan excludes.
inline bool expand(const std::uint8_t *raw,std::size_t bytes,std::uint16_t *picture,std::uint32_t count) {
    static constexpr std::uint8_t header[6]{};
    Decoder<no_crc> d;d.begin(picture,count,header);d.take(raw,bytes);
    return !d.failed() && !d.missing();
}
}
