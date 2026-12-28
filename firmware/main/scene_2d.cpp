#include "scene_2d.hpp"
#include "fluid_scene.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>

namespace lab::scene2d {
namespace {
uint32_t rgb(int r,int g,int b) { return uint32_t(r)<<16|uint32_t(g)<<8|uint32_t(b); }
uint32_t palette(int n) { return rgb(32+n*9%224,60+n*5%196,100+n*3%156); }
uint32_t random32(uint32_t &s) { s=s*1664525u+1013904223u;return s; }
void pixel(const Draw &d,Target t,int x,int y) {
    if(unsigned(x)>=unsigned(width) || unsigned(y)>=unsigned(height)) return;
    auto &p=t.color[y*width+x];
    if(d.kind==Kind::Add) {
        const int r=std::min(255,int(p>>11)*255/31+int((d.color>>16)&255));
        const int g=std::min(255,int((p>>5)&63)*255/63+int((d.color>>8)&255));
        const int b=std::min(255,int(p&31)*255/31+int(d.color&255));
        p=pack(rgb(r,g,b));
    } else p=pack(d.color);
}
void wire(const Request &r,std::vector<Draw> &out,Work &w) {
    static constexpr int edges[12][2]={{0,1},{1,3},{3,2},{2,0},{4,5},{5,7},{7,6},{6,4},{0,4},{1,5},{2,6},{3,7}};
    const int count=std::array<int,3>{16,64,144}[r.load];
    const int cols=int(std::sqrt(float(count))),rows=(count+cols-1)/cols;
    out.reserve(size_t(count)*12);
    for(int n=0;n<count;++n) {
        const float angle=r.frame*0.025f+n*0.17f;
        const float s=std::sin(angle),c=std::cos(angle),s2=std::sin(angle*0.7f),c2=std::cos(angle*0.7f);
        const float cell=std::min(float(width)/cols,float(height)/rows),scale=cell*0.92f;
        struct Point { int x,y; } p[8];
        for(int i=0;i<8;++i) {
            const float x=(i&1)?1.f:-1.f,y=(i&2)?1.f:-1.f,z=(i&4)?1.f:-1.f;
            const float xx=x*c+z*s,zz=-x*s+z*c,yy=y*c2-zz*s2;
            const float depth=4.f+y*s2+zz*c2;
            const float px=(n%cols+0.5f)*width/cols+xx*scale/depth;
            const float py=(n/cols+0.5f)*height/rows+yy*scale/depth;
            // CpuInteger first floors Q12.4, then floors to pixels. Preserve
            // that rule instead of rounding or clipping segment endpoints.
            p[i]={int(std::floor(px)),int(std::floor(py))};
        }
        for(const auto &e:edges) out.push_back({Kind::Line,p[e[0]].x,p[e[0]].y,p[e[1]].x,p[e[1]].y,palette(n+12)});
    }
    w.vertices=count*8;w.lines=count*12;
}
void particles(const Request &r,std::vector<Draw> &out,Work &w) {
    const int count=std::array<int,3>{512,2048,8192}[r.load];
    uint32_t seed=0x12345678;
    out.reserve(size_t(count));
    for(int n=0;n<count;++n) {
        seed=seed*1664525u+1013904223u;
        const float a=float(seed&65535)*0.000095874f+r.frame*0.012f;
        const float radius=20.f+float(seed>>16)*0.0021f;
        const int x=int(width*0.5f+std::cos(a)*radius*1.7f),y=int(height*0.5f+std::sin(a)*radius);
        out.push_back({Kind::Rect,x-1,y-1,x+1,y+1,palette(n)});
    }
    w.vertices=count;
}
void galaxy(const Request &r,std::vector<Draw> &out,Work &w) {
    const int count=std::array<int,3>{1024,4096,16384}[r.load];
    uint32_t seed=0x67616c61;
    out.reserve(size_t(count)+size_t(count)/16+425);
    for(int n=0;n<count;++n) {
        const float u=float(random32(seed)&65535)/65535.f;
        const float radius=8+std::sqrt(u)*260;
        const float jitter=(float(random32(seed)&65535)/65535.f-0.5f)*0.75f;
        const float omega=45.f/std::sqrt(radius*radius*radius);
        const float angle=radius*0.031f+(n%2)*3.14159265f+jitter+r.frame*omega;
        const int x=int(width*0.5f+radius*std::cos(angle));
        const int y=int(height*0.5f+radius*std::sin(angle)*0.52f);
        const bool blue=(seed&7)>2;
        out.push_back({Kind::Add,x,y,x,y,rgb(blue?50:180,blue?100:110,blue?200:50)});
        if((seed&31)==0) {
            out.push_back({Kind::Add,x+1,y,x+1,y,rgb(40,70,120)});
            out.push_back({Kind::Add,x,y+1,x,y+1,rgb(40,70,120)});
        }
    }
    for(int y=-8;y<=8;++y) for(int x=-12;x<=12;++x) {
        const float a=std::exp(-(x*x+y*y)/35.f);
        out.push_back({Kind::Add,width/2+x,height/2+y,width/2+x,height/2+y,rgb(int(255*a),int(220*a),int(150*a))});
    }
    w.vertices=count;
}
}

uint16_t pack(uint32_t c) { return uint16_t(((c>>8)&0xf800)|((c>>5)&0x07e0)|((c>>3)&0x001f)); }
void apply(const Draw &d,Target t) {
    if(!t.color) return;
    if(d.kind==Kind::Line) {
        int x=d.x0,y=d.y0;
        const int dx=std::abs(d.x1-x),sx=x<d.x1?1:-1;
        const int dy=-std::abs(d.y1-y),sy=y<d.y1?1:-1;
        int err=dx+dy;
        for(;;) {
            pixel(d,t,x,y);
            if(x==d.x1 && y==d.y1) break;
            const int twice=2*err;
            if(twice>=dy) {err+=dy;x+=sx;}
            if(twice<=dx) {err+=dx;y+=sy;}
        }
    } else if(d.kind==Kind::Rect) {
        const int x0=std::max(0,d.x0),x1=std::min(width-1,d.x1);
        const int y0=std::max(0,d.y0),y1=std::min(height-1,d.y1);
        for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x) pixel(d,t,x,y);
    } else if(d.kind==Kind::Pixel || d.kind==Kind::Add) pixel(d,t,d.x0,d.y0);
}
void apply(const std::vector<Draw> &draws,Target t) { for(const auto &d:draws) apply(d,t); }
void fade(Target t) {
    if(!t.color) return;
    for(int n=0;n<width*height;++n) {
        const auto p=t.color[n];
        t.color[n]=uint16_t((((p>>11)*29/32)<<11)|((((p>>5)&63)*29/32)<<5)|((p&31)*29/32));
    }
}

Scene::Scene()=default;
Scene::~Scene()=default;
bool Scene::prepare(const Request &r,std::vector<Draw> &out,Work &w,Boxes *boxes) {
    if(r.load<0 || r.load>=load_count) return false;
    if(r.scene!=lab::Scene::Wire && r.scene!=lab::Scene::Particles && r.scene!=lab::Scene::Galaxy && r.scene!=lab::Scene::Flow) return false;
    out.clear();w.vertices=0;w.lines=0;w.triangles=0;w.iterations=0;
    switch(r.scene) {
        case lab::Scene::Wire:wire(r,out,w);break;
        case lab::Scene::Particles:particles(r,out,w);break;
        case lab::Scene::Galaxy:galaxy(r,out,w);break;
        case lab::Scene::Flow:
            if(!fluid_)fluid_=std::make_unique<fluid::Scene>();
            return fluid_->prepare(r,out,w,boxes);
        default:return false;
    }
    return true;
}
}
