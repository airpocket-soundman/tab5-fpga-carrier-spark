#pragma once
#include "lab.hpp"
#include <algorithm>
namespace lab {
inline void fractal_sample_store(Target t,unsigned sx,unsigned sy,uint16_t color,unsigned scale) {
    const unsigned x=sx*scale,y=sy*scale;
    for(unsigned dy=0;dy<scale && y+dy<unsigned(height);++dy)
        std::fill_n(t.color+(y+dy)*width+x,std::min(scale,unsigned(width)-x),color);
}
// The source rows lie in the picture itself, one below the other from its top, each `width` long.
// Spreads them over the picture. From the bottom up: no source row is written before it is read.
inline void fractal_spread(std::uint16_t *color,unsigned source_width,unsigned source_height,unsigned scale) {
    if(scale<=1)return;
    std::uint16_t line[width];
    for(unsigned sy=source_height;sy-- >0;) {
        const auto *from=color+std::size_t(sy)*width;
        for(unsigned sx=0;sx<source_width;++sx)std::fill_n(line+sx*scale,std::min(scale,unsigned(width)-sx*scale),from[sx]);
        for(unsigned dy=0;dy<scale && sy*scale+dy<unsigned(height);++dy)std::copy_n(line,width,color+std::size_t(sy*scale+dy)*width);
    }
}
inline void fractal_sample_work(const Request &r,Work &w) {
    w.actualfractal_source_width=fractal_source_width(r);w.actualfractal_source_height=fractal_source_height(r);w.actualfractal_scale=r.fractal_scale;w.actualfractal_live_motion=r.fractal_live_motion;
}
}
