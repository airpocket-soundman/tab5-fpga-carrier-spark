#pragma once
#include "lab.hpp"
#include <algorithm>
#include <cmath>
// LIVE Mandelbrot zoom. The device computes on a whole Q12 step per pixel, so a zoom made of
// steps alone jumps (48 sizes in 54 s). Here the picture is computed on the next larger whole
// step and enlarged by the small rest, for both backends alike. STEP and BENCH never use this.
namespace lab {
inline bool fractal_zooms(const Request &r) {return r.fractal_live_motion && r.scene==Scene::Mandelbrot;}
constexpr uint32_t fractal_zoom_leg=540; // 30 Hz ticks: 9 s in, 9 s out, then the next place
struct FractalZoom {float pixel,left,top;int step,x0,y0;}; // Q12 units; pixel is the wanted size
inline FractalZoom fractal_zoom(uint32_t frame,unsigned scale) {
    constexpr float widest=32,closest=3,home_x=-2458,home_y=0,turn=.08f;
    constexpr int places[3][2]={{-1720,3000},{-6040,240},{-220,3660}};
    const uint32_t at=frame%(3*fractal_zoom_leg);const auto &place=places[at/fractal_zoom_leg];
    float u=float(at%fractal_zoom_leg)/(fractal_zoom_leg/2);if(u>1)u=2-u;
    // The same ratio every tick, with rounded turns.
    const float eased=(u<turn?u*u/(2*turn):u>1-turn?1-turn-(1-u)*(1-u)/(2*turn):u-turn/2)/(1-turn);
    FractalZoom z{};z.pixel=widest*std::pow(closest/widest,eased);
    const float k=(z.pixel-closest)/(widest-closest),x=place[0]+(home_x-place[0])*k,y=place[1]+(home_y-place[1])*k;
    z.left=x-width/2*z.pixel;z.top=y-height/2*z.pixel;
    z.step=int(std::floor(z.pixel*scale))+1;
    z.x0=int(std::floor(x-float(width)/(2*scale)*z.step));z.y0=int(std::floor(y-float(height)/(2*scale)*z.step));
    return z;
}
inline uint16_t fractal_mix(uint32_t a,uint32_t b,uint32_t weight) { // weight 0..31 of b
    constexpr uint32_t fields=0x07e0f81f;a=(a|a<<16)&fields;b=(b|b<<16)&fields;
    const uint32_t c=(a+(((b-a)*weight)>>5))&fields;return uint16_t(c|c>>16);
}
// Bilinear. left, top and step are in source pixels, 16.16.
inline void fractal_enlarge(const uint16_t *source,int source_width,int source_height,uint16_t *shown,int left,int top,int step,int from=0,int to=height) {
    for(int y=from;y<to;++y) {
        const int v=std::clamp(top+y*step,0,(source_height-1)*65536);const unsigned wy=(v>>11)&31;
        const uint16_t *a=source+(v>>16)*source_width,*b=source+std::min(source_height-1,(v>>16)+1)*source_width;uint16_t *out=shown+y*width;
        for(int x=0;x<width;++x) {
            const int u=std::clamp(left+x*step,0,(source_width-1)*65536),i=u>>16,j=std::min(source_width-1,i+1);const unsigned wx=(u>>11)&31;
            if(a[i]==a[j] && b[i]==b[j] && a[i]==b[i])out[x]=a[i];
            else out[x]=fractal_mix(fractal_mix(a[i],a[j],wx),fractal_mix(b[i],b[j],wx),wy);
        }
    }
}
// computed: the picture of the whole step, already repeated to width x height.
// from, to: the rows of the shown picture, so that two cores can share the work.
inline void fractal_zoom_enlarge(const Request &r,const uint16_t *computed,uint16_t *shown,int from=0,int to=height) {
    const auto z=fractal_zoom(r.frame,r.fractal_scale);const float k=65536.f*r.fractal_scale/z.step;
    fractal_enlarge(computed,width,height,shown,int((z.left-z.x0)*k),int((z.top-z.y0)*k),int(z.pixel*k),from,to);
}
}
