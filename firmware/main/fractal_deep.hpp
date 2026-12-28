#pragma once
#include "fractal_reference.h"
#include "fractal_zoom.hpp"
#include <atomic>
// Deep Mandelbrot zoom for the CPU, by perturbation: one orbit is computed in double, and every
// pixel follows only its small distance from it, in float. A float alone breaks near 1e5.
// One picture per doubling is computed ahead by one task (compute_row); the other enlarges the
// finished ones (advance, show), so slow pictures slow the zoom down and do not stop it.
namespace lab {
class DeepZoom {
public:
    static constexpr int grid_width=width/2,grid_height=height/2,last=27,first_limit=300,limit_step=150; // 2^27: 130 million times
    static constexpr size_t picture_pixels=size_t(grid_width)*grid_height;
    static constexpr int limit(int key) {return first_limit+limit_step*key;}
    static constexpr size_t orbit_points=size_t(first_limit+limit_step*last)+1;
    static constexpr size_t storage_bytes=orbit_points*2*sizeof(float)+(last+1)*picture_pixels*sizeof(uint16_t);
    // storage: storage_bytes, aligned for a float.
    void start(void *storage) {
        zx=static_cast<float *>(storage);zy=zx+orbit_points;pictures=reinterpret_cast<uint16_t *>(zy+orbit_points);
        double x=0,y=0;points=0;
        for(;points<orbit_points;) {
            zx[points]=float(x);zy[points]=float(y);++points;
            if(x*x+y*y>=bailout)break;
            const double n=x*x-y*y+center_x;y=2*x*y+center_y;x=n;
        }
        for(int i=0;i<256;++i)colors[i]=fractal_mix(fractal_vivid_palette(i>>3,32),fractal_vivid_palette((i>>3)+1,32),(i&7)*4);
        rows.store(0,std::memory_order_release);
    }
    bool started() const {return zx;}
    // The computing task. False when there is nothing to do.
    bool compute_row() {
        if(restart.exchange(false,std::memory_order_acq_rel)) // Picture 0 stays; the others are written again with the same values.
            rows.store(grid_height,std::memory_order_release);
        const int at=rows.load(std::memory_order_relaxed),key=at/grid_height,y=at%grid_height;
        if(!started() || key>last)return false;
        const float pixel=float(std::ldexp(3.0/grid_width,-key));uint16_t *out=picture(key)+y*grid_width;
        const int dy=y-grid_height/2;
        // Every other pixel of every other row was already a pixel of the wider picture.
        const uint16_t *wider=key && !(dy&1)?picture(key-1)+(grid_height/2+dy/2)*grid_width+grid_width/2:nullptr;
        for(int x=0;x<grid_width;++x) {
            const int dx=x-grid_width/2;
            if(wider && !(dx&1) && wider[dx/2]) {out[x]=wider[dx/2];continue;} // 0: may escape under the higher limit
            out[x]=color(float(dx)*pixel,float(dy)*pixel,key);
        }
        rows.store(at+1,std::memory_order_release);return true;
    }
    // The showing task. seconds: since the last picture.
    void advance(float seconds) {
        if(restart.load(std::memory_order_acquire))return; // until the computing task has seen it
        seconds=std::min(seconds,.1f);
        const float computed=float(rows.load(std::memory_order_acquire))/grid_height-1;
        if(computed<0)return;
        float wanted;
        if(inward) {
            // Stays behind the computed front, so the speed follows the speed of the computation.
            const float end=last+.6f,front=computed>=last?end+.3f:computed;
            wanted=std::clamp((front-depth_)/lead,0.f,fastest);
            if(depth_>=end)inward=false;
        } else {
            wanted=-std::min(outward,depth_/.7f+.05f);
            if(depth_<=0) {inward=true;rate=0;restart.store(true,std::memory_order_release);return;}
        }
        rate+=(wanted-rate)*std::min(1.f,seconds/.4f);
        if(!inward)rate=std::max(rate,wanted); // brakes in time for the top
        depth_=std::clamp(depth_+rate*seconds,0.f,inward?std::min(computed,float(last))+.999f:last+.999f);
    }
    bool show(uint16_t *shown) const {
        if(rows.load(std::memory_order_acquire)<grid_height)return false;
        const int key=int(depth_);const float step=float(grid_width)/width*std::exp2(-(depth_-key));
        fractal_enlarge(picture(key),grid_width,grid_height,shown,int((grid_width/2-width/2*step)*65536),int((grid_height/2-height/2*step)*65536),int(step*65536));
        return true;
    }
    float depth() const {return depth_;} // in doublings
    float speed() const {return rate;}
    bool zooming_in() const {return inward;} // out: only finished pictures are shown again
    // dx, dy: distance from the centre. 0 is kept for points that never escape.
    uint16_t color(float cx,float cy,int key) const {
        if(key<9 && inside(cx,cy))return 0;
        const int most=limit(key),final=int(points)-1;float dx=0,dy=0;int m=0;
        for(int i=1;i<=most;++i) {
            const float ax=2*zx[m]+dx,ay=2*zy[m]+dy,nx=ax*dx-ay*dy+cx;dy=ax*dy+ay*dx+cy;dx=nx;++m;
            const float x=zx[m]+dx,y=zy[m]+dy,size=x*x+y*y;
            if(size>=bailout) {
                const float smooth=float(i)+1-std::log2(.5f*std::log2(size));
                return colors[int(std::log2(std::max(1.f,smooth))*72)&255];
            }
            // Closer to 0 than to the orbit: follow the start of the orbit from here (rebasing).
            if(size<dx*dx+dy*dy || m==final) {dx=x;dy=y;m=0;}
        }
        return 0;
    }
    static constexpr double center_x=0.281709810346365,center_y=0.009594680607318877;
private:
    static constexpr float bailout=64,lead=2.5f,fastest=.8f,outward=3.f;
    // The two big bodies in closed form; their points would all run to the limit.
    static bool inside(float dx,float dy) {
        const float x=float(center_x)+dx,y=float(center_y)+dy,q=(x-.25f)*(x-.25f)+y*y;
        return q*(q+x-.25f)<=.25f*y*y || (x+1)*(x+1)+y*y<=.0625f;
    }
    uint16_t *picture(int key) const {return pictures+size_t(key)*picture_pixels;}
    float *zx=nullptr,*zy=nullptr;uint16_t *pictures=nullptr;size_t points=0;uint16_t colors[256]{};
    std::atomic<int> rows{0};std::atomic<bool> restart{false};bool inward=true;
    float depth_=0,rate=0;
};
}
