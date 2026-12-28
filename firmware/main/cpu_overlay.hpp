#pragma once
// Trial: translucent and textured pictures laid over a finished picture by the CPU, whoever drew
// what is below. Nothing is depth tested: the sprites are always in front.
// A sprite covers a quarter of the picture (320x180), so four of them are one whole screen.
#include <algorithm>
#include <cstddef>
#include <cstdint>
namespace cpu_overlay {
constexpr int width=640,height=360,sprite_width=320,sprite_height=180,most=16,side=64;
enum class Kind:std::uint8_t {None,Flat,Texture,Mixed}; // Mixed: the first half of the sprites flat, the others textured
constexpr unsigned flat_weight=6;
// RGB565 spread over 32 bits with room for a factor of 16 above each channel.
constexpr std::uint32_t mask=0x07e0f81f,half=8u*(1u|1u<<11|1u<<21);
constexpr std::uint32_t spread(std::uint32_t c) {return (c|c<<16)&mask;}
constexpr std::uint16_t gather(std::uint32_t s) {s&=mask;return std::uint16_t(s|s>>16);}
// Each channel (old*(16-weight)+colour*weight+8)/16: the sum of circuit 6560.
constexpr std::uint16_t blend(std::uint16_t old,std::uint32_t added,std::uint32_t keep) {return gather((spread(old)*keep+added)>>4);}
struct Texel {std::uint32_t added,keep;}; // added: colour*weight+half
constexpr Texel texel(std::uint16_t colour,unsigned weight) {return {spread(colour)*weight+half,16-weight};}
inline void make_texture(Texel *t) { // a soft round cloud with coloured rings, weights 0..12
    for(int y=0;y<side;++y)for(int x=0;x<side;++x) {
        const int dx=2*x-side+1,dy=2*y-side+1,d=dx*dx+dy*dy,edge=side*side;
        const unsigned weight=d>=edge?0u:unsigned(12*(edge-d)/edge)+((x^y)&8?1u:0u);
        const unsigned r=unsigned(31-(x>>2)),g=unsigned(20+(d>>7&31)),b=unsigned(y>>1);
        t[y*side+x]=texel(std::uint16_t(r<<11|std::min(g,63u)<<5|b),std::min(weight,12u));
    }
}
struct Sprite {int x,y;std::uint16_t colour;std::int32_t u,v,du,dv;}; // u,v 16.16 texels at the top left; du,dv per pixel to the right
struct Picture {
    Kind kind=Kind::None;unsigned count=0,flats=0; // sprites 0..flats-1 are flat
    const Texel *texture=nullptr;Sprite sprites[most]{};
    void place(Kind k,unsigned n,std::uint32_t frame,const Texel *t) {
        kind=n && (k==Kind::Flat || t)?k:Kind::None;count=std::min<unsigned>(n,most);texture=t;
        flats=kind==Kind::Flat?count:kind==Kind::Mixed?count/2:0;
        static constexpr std::uint16_t colours[4]={0xfd20,0x05ff,0xf81f,0x07e8};
        const auto swing=[](std::uint32_t at,int range) {const int p=int(at%unsigned(2*range));return p<range?p:2*range-p;};
        for(unsigned i=0;i<count;++i) {
            const std::uint32_t at=frame*(1+i%3)+i*97;auto &s=sprites[i];
            s.x=swing(at,width-sprite_width);s.y=swing(at*2/3+i*41,height-sprite_height);s.colour=colours[i%4];
            // Turned a little and shrunk or enlarged: a real affine lookup in both directions.
            const int turn=swing(at+i*13,256)-128;
            s.du=(65536*side)/sprite_width;s.dv=turn*48;s.u=0;s.v=0;
        }
    }
    // Rows y..y+rows-1 of the picture are at out, 640 pixels each. Any split into rows gives the same picture.
    // first: the sprites before it are left out (someone else has drawn them).
    void rows(std::uint16_t *out,int y,int rows,unsigned first=0) const {
        if(kind==Kind::None)return;
        for(unsigned i=first;i<count;++i) {
            const auto &s=sprites[i];const int from=std::max(y,s.y),to=std::min(y+rows,s.y+sprite_height);
            for(int row=from;row<to;++row) {
                auto *p=out+(row-y)*width+s.x;auto *const end=p+sprite_width;
                if(i<flats) {
                    const auto t=texel(s.colour,flat_weight);
                    for(;p<end;p+=2) {p[0]=blend(p[0],t.added,t.keep);p[1]=blend(p[1],t.added,t.keep);}
                } else {
                    // Across the rows the step is the one along the columns, turned by 90 degrees.
                    std::uint32_t u=std::uint32_t(s.u-(row-s.y)*s.dv),v=std::uint32_t(s.v+(row-s.y)*((65536*side)/sprite_height));
                    for(;p<end;++p) {
                        const auto &t=texture[(v>>16&(side-1))*side+(u>>16&(side-1))];
                        *p=blend(*p,t.added,t.keep);u+=std::uint32_t(s.du);v+=std::uint32_t(s.dv);
                    }
                }
            }
        }
    }
};
// For the strips of the picture being received: laid over each piece as it becomes pixels.
// Set by the drawing task while no strip is on its way.
struct Early {
    const Picture *picture=nullptr;const std::uint16_t *base=nullptr;unsigned first=0;
    // out: where the pixels are now; home: their place in the picture. Whole rows.
    void lay(std::uint16_t *out,const void *home,std::size_t bytes) const {
        if(!picture)return;
        const auto at=static_cast<const std::uint16_t *>(home)-base;
        if(at<0 || at>=std::ptrdiff_t(width)*height)return;
        picture->rows(out,int(at/width),int(bytes/(width*2)),first);
    }
};
inline Early early;
}
