#pragma once
// A strip on its way to the picture in PSRAM: the pixels are written to small bands in
// internal RAM, and a DMA engine copies each full band while the next one is filled.
// Portable; the device engine is strip_dma.hpp, the PC tests use a fake one.
//
// Engine: std::uint8_t *band(unsigned i)                  band_bytes+slack bytes, 64-byte aligned
//         bool start(unsigned i,std::size_t at,std::size_t n)  copies band i to picture+at
//         bool busy()                                     the copy still runs
//         bool late()                                     ... for longer than any copy can take
//         void abort()                                    stops it; afterwards nothing is written
//         std::uint32_t clock()                           for the two time sums
#include "strip_rle.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>
namespace strip_band {
constexpr unsigned count=2;
constexpr std::size_t row_bytes=1280,band_bytes=4*row_bytes,slack=strip_rle::window_slack,line_bytes=64;
static_assert(band_bytes%line_bytes==0 && slack%line_bytes==0,"DMA and CPU must not share a cache line");
// Only whole cache lines may be written behind the cache; everything else takes the CPU path.
inline bool aligned(const void *picture,std::size_t length) {
    return length && !(reinterpret_cast<std::uintptr_t>(picture)%line_bytes) && !(length%line_bytes);
}
template<class Engine> class Writer {
    Engine &engine;std::size_t total,sent=0,filled=0;unsigned at=0;bool lost_=false;
    std::uint32_t waited_=0,started_=0;
    template<class Service> bool wait(Service &&service) {
        const auto begin=engine.clock();bool ok=true;
        while(engine.busy()) {
            // Looked at again: this task may have slept between the two questions.
            if(engine.late() && engine.busy()) {engine.abort();ok=false;break;}
            service();
        }
        waited_+=engine.clock()-begin;return ok;
    }
    bool start(std::size_t n) {
        const auto begin=engine.clock();const bool ok=engine.start(at,sent,n);
        started_+=engine.clock()-begin;return ok;
    }
public:
    Writer(Engine &e,std::size_t length):engine(e),total(length){}
    Writer(const Writer &)=delete;
    Writer &operator=(const Writer &)=delete;
    bool open() const {return sent<total;}
    // A copy failed. The bytes are still taken, so that the link stays in step, but the
    // picture is incomplete and nothing more is copied: the strip must be read again.
    bool lost() const {return lost_;}
    std::uint32_t waited() const {return waited_;}   // clocks spent waiting for a copy
    std::uint32_t started() const {return started_;} // clocks spent starting copies
    std::uint8_t *band() {return engine.band(at);}
    std::size_t room() const {return std::min(band_bytes,total-sent);}
    // The band is full: waits for the copy before it, starts this one, goes on in the other band.
    template<class Service> void submit(Service &&service) {
        const auto n=room();
        if(!lost_ && (!wait(service) || !start(n)))lost_=true;
        sent+=n;filled=0;at=(at+1)%count;
    }
    // No copy runs after this, whether the strip is complete or not.
    template<class Service> void finish(Service &&service) {if(!wait(service))lost_=true;}
    void fail() {lost_=true;}
    // Compact replies. The decoder began with (band(),pixels,header,room()/2).
    template<class Decoder,class Service> void take(Decoder &decoder,const std::uint8_t *p,std::size_t n,Service &&service) {
        for(;;) {
            const auto used=decoder.take(p,n);p+=used;n-=used;
            if(decoder.failed() || !open() || !decoder.full())return;
            submit(service);
            if(open())decoder.window(reinterpret_cast<std::uint16_t *>(band()),std::uint32_t(room()/2));
        }
    }
    // Plain pixels. Copy: (crc,out,bytes,count)->crc. Returns the bytes used, at most what is left.
    template<class Copy,class Service> std::size_t take(Copy &&copy,std::uint32_t &crc,const std::uint8_t *p,std::size_t n,Service &&service) {
        const auto *const begin=p;
        while(n && open()) {
            const auto part=std::min(n,room()-filled);
            crc=copy(crc,band()+filled,p,part);filled+=part;p+=part;n-=part;
            if(filled==room())submit(service);
        }
        return std::size_t(p-begin);
    }
};
}
