#include "lab.hpp"
#include "scene_geometry.hpp"
#include "fractal_sampling.hpp"
#include "fractal_zoom.hpp"
#include "scene_2d.hpp"
#include "demo_scenes.hpp"
#if __has_include("fire_fixed.h")
#include "fire_fixed.h"
#define LAB_HAS_FIRE_FIXED 1
#else
#define LAB_HAS_FIRE_FIXED 0
#endif
#include "../reference/cpp/integer_raster.hpp"
#include "fast_raster.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <numeric>
#include <vector>

namespace lab {
namespace {
uint16_t rgb(int r, int g, int b) { return uint16_t(((r & 248) << 8) | ((g & 252) << 3) | (b >> 3)); }
uint16_t palette(int n) { return rgb(32 + (n * 9 % 224), 60 + (n * 5 % 196), 100 + (n * 3 % 156)); }
uint16_t cube_face_color(int object,int face_triangle) {
    if(!visual_profile) return palette(face_triangle*7+object);
    static constexpr unsigned base[8][3]={{255,112,64},{64,200,255},{255,208,64},{144,112,255},
        {72,232,168},{255,112,184},{112,168,255},{224,224,240}};
    static constexpr unsigned shade[6]={66,100,78,92,54,84};
    const auto &c=base[unsigned(object)%8];const unsigned light=shade[unsigned(face_triangle)/2];
    return rgb(int(c[0]*light/100),int(c[1]*light/100),int(c[2]*light/100));
}
void pixel(Target t, int x, int y, uint16_t c) {
    if (unsigned(x) < width && unsigned(y) < height) t.color[y * width + x] = c;
}
void line(Target t, int x0, int y0, int x1, int y1, uint16_t c) {
    int dx = std::abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -std::abs(y1 - y0), sy = y0 < y1 ? 1 : -1, err = dx + dy;
    for (;;) {
        pixel(t, x0, y0, c);
        if (x0 == x1 && y0 == y1) break;
        int e = 2 * err;
        if (e >= dy) { err += dy; x0 += sx; }
        if (e <= dx) { err += dx; y0 += sy; }
    }
}
struct V { float x, y, z; };
float edge(V a, V b, float x, float y) { return (x-a.x)*(b.y-a.y)-(y-a.y)*(b.x-a.x); }
void triangle(Target t, V a, V b, V c, uint16_t color) {
    float area = edge(a,b,c.x,c.y);
    if (std::abs(area) < 0.01f) return;
    if (area < 0) { std::swap(b,c); area = -area; }
    int x0 = std::max(0, int(std::floor(std::min({a.x,b.x,c.x}))));
    int x1 = std::min(width-1, int(std::ceil(std::max({a.x,b.x,c.x}))));
    int y0 = std::max(0, int(std::floor(std::min({a.y,b.y,c.y}))));
    int y1 = std::min(height-1, int(std::ceil(std::max({a.y,b.y,c.y}))));
    const float inverse = 1.f / area;
    for (int y=y0; y<=y1; ++y) {
        float wa = edge(b,c,x0+0.5f,y+0.5f), wb = edge(c,a,x0+0.5f,y+0.5f);
        float wc = edge(a,b,x0+0.5f,y+0.5f);
        for (int x=x0; x<=x1; ++x) {
            if (wa>=0 && wb>=0 && wc>=0) {
                // Interpolate reciprocal camera depth for perspective-correct visibility.
                float iz = (wa*a.z + wb*b.z + wc*c.z)*inverse;
                uint16_t z = uint16_t(std::min(65535.f, iz*50000.f));
                int p = y*width+x;
                if (z > t.depth[p]) { t.depth[p]=z; t.color[p]=color; }
            }
            wa += c.y-b.y; wb += a.y-c.y; wc += b.y-a.y;
        }
    }
}
void cubes(const Request &r, Target t, Work &w) {
    static constexpr int edges[12][2]={{0,1},{1,3},{3,2},{2,0},{4,5},{5,7},{7,6},{6,4},{0,4},{1,5},{2,6},{3,7}};
    static constexpr int faces[12][3]={{0,1,3},{0,3,2},{4,6,7},{4,7,5},{0,4,5},{0,5,1},{2,3,7},{2,7,6},{0,2,6},{0,6,4},{1,5,7},{1,7,3}};
    int count = std::array<int,3>{16,64,144}[r.load];
    int cols = int(std::sqrt(float(count))), rows=(count+cols-1)/cols;
    for (int n=0; n<count; ++n) {
        float angle = r.frame * 0.025f + n*0.17f;
        float s=std::sin(angle), c=std::cos(angle), s2=std::sin(angle*0.7f), c2=std::cos(angle*0.7f);
        float cell=std::min(float(width)/cols,float(height)/rows), scale=cell*0.92f;
        V p[8];
        for (int i=0;i<8;++i) {
            float x=(i&1)?1.f:-1.f, y=(i&2)?1.f:-1.f, z=(i&4)?1.f:-1.f;
            float xx=x*c+z*s, zz=-x*s+z*c, yy=y*c2-zz*s2, depth=4.f+y*s2+zz*c2;
            p[i]={(n%cols+0.5f)*width/cols+xx*scale/depth,
                  (n/cols+0.5f)*height/rows+yy*scale/depth,1.f/depth};
        }
        w.vertices+=8;
        if (r.scene==Scene::Wire) {
            for (auto &e:edges) line(t,int(p[e[0]].x),int(p[e[0]].y),int(p[e[1]].x),int(p[e[1]].y),palette(n+12));
            w.lines+=12;
        } else {
            for (int f=0;f<12;++f) triangle(t,p[faces[f][0]],p[faces[f][1]],p[faces[f][2]],cube_face_color(n,f));
            w.triangles+=12;
        }
    }
}
void fractal(const Request &r, Target t, Work &w) {
    int limit=std::array<int,3>{24,64,128}[r.load];
    float phase=r.frame*0.013f;
    const bool zooms=fractal_zooms(r);const auto view=fractal_zoom(r.frame,r.fractal_scale);
    // LIVE Julia only changes its shape.
    float zoom=r.fractal_live_motion?1.2f:1.f+0.45f*std::sin(phase*0.3f);
    float jx=-0.72f+0.08f*std::cos(phase), jy=0.2f+0.08f*std::sin(phase);
    fractal_sample_work(r,w);
    for (unsigned sy=0;sy<fractal_source_height(r);++sy) for (unsigned sx=0;sx<fractal_source_width(r);++sx) {
        const int x=int(sx)*r.fractal_scale,y=int(sy)*r.fractal_scale;
        float px=(x-width*0.5f)*(3.4f/width)/zoom, py=(y-height*0.5f)*(3.4f/width)/zoom;
        if(zooms) {px=(view.x0+int(sx)*view.step)/4096.f+0.6f;py=(view.y0+int(sy)*view.step)/4096.f;}
        bool julia=r.scene==Scene::Julia;
        float zx=julia?px:0, zy=julia?py:0, cx=julia?jx:px-0.6f, cy=julia?jy:py;
        int i=0;
        while (zx*zx+zy*zy<4 && i<limit) { float next=zx*zx-zy*zy+cx; zy=2*zx*zy+cy; zx=next; ++i; }
        w.iterations+=i;
        const uint16_t color=vivid_fractals?fractal_palette_mode(unsigned(i),unsigned(limit),2):
            (i==limit?rgb(3,8,20):palette(i*3));
        fractal_sample_store(t,sx,sy,color,r.fractal_scale);
    }
}
void particles(const Request &r, Target t, Work &w) {
    int count=std::array<int,3>{512,2048,8192}[r.load];
    uint32_t seed=0x12345678;
    for (int n=0;n<count;++n) {
        seed=seed*1664525u+1013904223u;
        float a=float(seed&65535)*0.000095874f+r.frame*0.012f;
        float radius=20.f+float(seed>>16)*0.0021f;
        int x=int(width*0.5f+std::cos(a)*radius*1.7f), y=int(height*0.5f+std::sin(a)*radius);
        uint16_t color=palette(n);
        for(int dy=-1;dy<=1;++dy) for(int dx=-1;dx<=1;++dx) pixel(t,x+dx,y+dy,color);
    }
    w.vertices=count;
}
uint32_t random32(uint32_t &s) { s=s*1664525u+1013904223u; return s; }
void glow(Target t,int x,int y,int r,int g,int b) {
    if(unsigned(x)>=width || unsigned(y)>=height) return;
    auto &p=t.color[y*width+x];
    p=rgb(std::min(255,int((p>>11)*255/31)+r),std::min(255,int(((p>>5)&63)*255/63)+g),std::min(255,int((p&31)*255/31)+b));
}
void galaxy(const Request &r,Target t,Work &w) {
    int count=std::array<int,3>{1024,4096,16384}[r.load];
    uint32_t seed=0x67616c61;
    for(int n=0;n<count;++n) {
        float u=float(random32(seed)&65535)/65535.f;
        float radius=8+std::sqrt(u)*260;
        float jitter=(float(random32(seed)&65535)/65535.f-0.5f)*0.75f;
        // Circular Kepler orbits around one fixed central point mass.
        float omega=45.f/std::sqrt(radius*radius*radius);
        float angle=radius*0.031f+(n%2)*3.14159265f+jitter+r.frame*omega;
        int x=int(width*0.5f+radius*std::cos(angle));
        int y=int(height*0.5f+radius*std::sin(angle)*0.52f);
        bool blue=(seed&7)>2;
        glow(t,x,y,blue?50:180,blue?100:110,blue?200:50);
        if((seed&31)==0) { glow(t,x+1,y,40,70,120); glow(t,x,y+1,40,70,120); }
    }
    for(int y=-8;y<=8;++y) for(int x=-12;x<=12;++x) {
        float a=std::exp(-(x*x+y*y)/35.f);
        glow(t,width/2+x,height/2+y,int(255*a),int(220*a),int(150*a));
    }
    w.vertices=count;
}
float noise(int x,int y,int frame) {
    uint32_t v=uint32_t(x)*374761393u+uint32_t(y)*668265263u+uint32_t(frame)*2246822519u;
    v=(v^(v>>13))*1274126177u; return float((v^(v>>16))&65535)/65535.f;
}
float smooth_noise(float x,float y,int frame) {
    int ix=int(std::floor(x)),iy=int(std::floor(y)); float fx=x-ix,fy=y-iy;
    fx=fx*fx*(3-2*fx); fy=fy*fy*(3-2*fy);
    float a=noise(ix,iy,frame)*(1-fx)+noise(ix+1,iy,frame)*fx;
    float b=noise(ix,iy+1,frame)*(1-fx)+noise(ix+1,iy+1,frame)*fx;
    return a*(1-fy)+b*fy;
}
void fire(const Request &r,Target t,Work &w) {
    int octaves=std::array<int,3>{2,4,6}[r.load];
    float time=r.frame*0.045f;
    for(int y=0;y<height;++y) for(int x=0;x<width;++x) {
        float nx=(x-width*0.5f)/(width*0.5f),h=float(height-1-y)/height;
        float turbulence=0,amp=0.5f,freq=3;
        for(int o=0;o<octaves;++o) {
            turbulence+=amp*smooth_noise(nx*freq+12,h*freq-time*(1+o*0.2f),17+o);
            freq*=2; amp*=0.5f;
        }
        float heat=std::clamp((1-h)*1.5f-std::abs(nx)*(0.5f+h)+turbulence*0.85f-0.7f,0.f,1.f);
        t.color[y*width+x]=rgb(int(std::min(1.f,heat*3)*255),int(std::clamp(heat*3-0.8f,0.f,1.f)*240),int(std::clamp(heat*4-2.5f,0.f,1.f)*160));
    }
    w.iterations=width*height*octaves;
}
} // namespace
Cpu::Cpu()=default;
Cpu::~Cpu()=default;
const char *name(Scene s) {
    if(visual_profile && s==Scene::Polygon) return "Rotating cubes / Z-buffer";
    static const char *names[]={"Wireframe fleet","Solid / Z-buffer","Mandelbrot zoom","Julia morph","Particle vortex","Kepler galaxy","Procedural fire","Fluid past a cylinder"};
    return names[int(s)];
}
const char *load_name(int load) { return std::array<const char *,3>{"LIGHT","MEDIUM","HEAVY"}[load]; }
bool Cpu::render(const Request &r, Target t, Work &w) {
    if(!fractal_request_valid(r))return false;
    if (!t.color || !t.depth || r.load<0 || r.load>=load_count || int(r.scene)<0 || int(r.scene)>=scene_count) return false;
    w={};
    std::fill(t.color,t.color+width*height,rgb(5,10,23));
    if (r.scene==Scene::Polygon) std::fill(t.depth,t.depth+width*height,0);
    if(r.scene==Scene::Flow) {
        static scene2d::Scene solver;static std::vector<scene2d::Draw> draws; // application task only
        if(!solver.prepare(r,draws,w))return false;
        std::fill(t.depth,t.depth+width*height,0);scene2d::apply(draws,t);return true;
    }
    if(uses_demo_mesh(r)) {
        std::fill(t.depth,t.depth+width*height,0);
        std::vector<GpuTriangle> mesh;if(!cube_triangles(r,mesh,w))return false;
        for(const auto &tri:mesh) {
            V v[3];for(int i=0;i<3;++i)v[i]={float(tri.v[i].x)/16.f,float(tri.v[i].y)/16.f,float(tri.v[i].z)/50000.f};
            triangle(t,v[0],v[1],v[2],tri.color);
        }
        return true;
    }
    switch(r.scene) {
        case Scene::Wire: case Scene::Polygon: cubes(r,t,w); break;
        case Scene::Mandelbrot: case Scene::Julia: fractal(r,t,w); break;
        case Scene::Particles: particles(r,t,w); break;
        case Scene::Galaxy: galaxy(r,t,w); break;
        case Scene::Fire: fire(r,t,w); break;
        case Scene::Flow: break; // drawn above from the solved flow
    }
    return true;
}
bool cube_triangles(const Request &r,std::vector<GpuTriangle> &out,Work &w) {
    if(uses_demo_mesh(r))return demo::build(r,out,w);
    static constexpr int faces[12][3]={{0,1,3},{0,3,2},{4,6,7},{4,7,5},{0,4,5},{0,5,1},{2,3,7},{2,7,6},{0,2,6},{0,6,4},{1,5,7},{1,7,3}};
    const int count=std::array<int,3>{16,64,144}[r.load];
    const int cols=int(std::sqrt(float(count))), rows=(count+cols-1)/cols;
    out.clear();
    for (int n=0; n<count; ++n) {
        const float angle=r.frame*0.025f+n*0.17f;
        const float s=std::sin(angle), c=std::cos(angle), s2=std::sin(angle*0.7f), c2=std::cos(angle*0.7f);
        const float cell=std::min(float(width)/cols,float(height)/rows), scale=cell*0.92f;
        integer_raster::Vertex p[8];
        for (int i=0; i<8; ++i) {
            const float x=(i&1)?1.f:-1.f, y=(i&2)?1.f:-1.f, z=(i&4)?1.f:-1.f;
            const float xx=x*c+z*s, zz=-x*s+z*c, yy=y*c2-zz*s2;
            const float camera_depth=4.f+y*s2+zz*c2;
            // This fixed cube scene stays beyond depth 4-sqrt(3)>2.26.
            // It does not expose a general mesh/near-plane clipping API.
            if (!std::isfinite(camera_depth) || camera_depth<=0.f) return false;
            const float px=(n%cols+0.5f)*width/cols+xx*scale/camera_depth;
            const float py=(n/cols+0.5f)*height/rows+yy*scale/camera_depth;
            const auto qx=std::int64_t(std::floor(px*16.f)), qy=std::int64_t(std::floor(py*16.f));
            const auto qz=std::int64_t(std::floor(50000.f/camera_depth));
            if (qx < -32768 || qx > 32767 || qy < -32768 || qy > 32767 || qz<0 || qz>65535) return false;
            p[i]={qx,qy,qz};
        }
        w.vertices+=8;
        for(int f=0;f<12;++f) {
            const auto &a=p[faces[f][0]],&b=p[faces[f][1]],&c=p[faces[f][2]];
            // Seen from outside every face lists its corners in the direction of a positive area.
            if(r.near_faces_only && integer_raster::edge(a,b,c.x,c.y)<=0)continue;
            out.push_back({{a,b,c},cube_face_color(n,f)});++w.triangles;
        }
    }
    return true;
}

static bool model_scene_flag=false;
bool model_scene_enabled() { return model_scene_flag; }
void set_model_scene(bool selected) { model_scene_flag=selected; }
void model_cube(model_vertex_t vertices[8],model_triangle_t triangles[12]) {
    static constexpr int faces[12][3]={{0,1,3},{0,3,2},{4,6,7},{4,7,5},{0,4,5},{0,5,1},{2,3,7},{2,7,6},{0,2,6},{0,6,4},{1,5,7},{1,7,3}};
    for(int i=0;i<8;++i) vertices[i]={int16_t((i&1)?model_unit:-model_unit),int16_t((i&2)?model_unit:-model_unit),int16_t((i&4)?model_unit:-model_unit)};
    for(int f=0;f<12;++f) triangles[f]={uint8_t(faces[f][0]),uint8_t(faces[f][1]),uint8_t(faces[f][2]),cube_face_color(0,f)};
}
static int16_t q14(float value) { return int16_t(std::lround(value*16384.f)); }
bool model_instances(const Request &r,std::vector<ModelInstance> &out,Work &w) {
    if(r.load<0 || r.load>=load_count) return false;
    model_vertex_t vertices[8];model_triangle_t triangles[12];model_cube(vertices,triangles);
    const int count=std::array<int,3>{16,64,144}[r.load];
    const int cols=int(std::sqrt(float(count))), rows=(count+cols-1)/cols;
    out.assign(size_t(count),ModelInstance{});
    for(int n=0;n<count;++n) {
        const float angle=r.frame*0.025f+n*0.17f;
        const float s=std::sin(angle), c=std::cos(angle), s2=std::sin(angle*0.7f), c2=std::cos(angle*0.7f);
        const float cell=std::min(float(width)/cols,float(height)/rows), scale=cell*0.92f;
        auto &inst=out[size_t(n)];
        // Same rotation as cube_triangles(): xx,yy and camera depth offset.
        inst.pose.rotation[0]=q14(c);     inst.pose.rotation[1]=0;       inst.pose.rotation[2]=q14(s);
        inst.pose.rotation[3]=q14(s*s2);  inst.pose.rotation[4]=q14(c2); inst.pose.rotation[5]=q14(-c*s2);
        inst.pose.rotation[6]=q14(-s*c2); inst.pose.rotation[7]=q14(s2); inst.pose.rotation[8]=q14(c*c2);
        inst.pose.translation[0]=0;inst.pose.translation[1]=0;inst.pose.translation[2]=int16_t(4*model_unit);
        const auto focal=std::lround(scale*16.f),cx=std::lround((n%cols+0.5f)*width/cols*16.f),cy=std::lround((n/cols+0.5f)*height/rows*16.f);
        if(focal<1 || focal>32767 || cx<-32768 || cx>32767 || cy<-32768 || cy>32767) return false;
        inst.pose.focal=int16_t(focal);inst.pose.center_x=int16_t(cx);inst.pose.center_y=int16_t(cy);inst.pose.depth_shift=0;
        model_project(&inst.pose,vertices,8,inst.screen);
        bool first=true;
        for(const auto &v:inst.screen) {
            if(!v.valid) continue;
            if(first) {inst.xmin=inst.xmax=v.x;inst.ymin=inst.ymax=v.y;first=false;inst.any_valid=true;}
            else {inst.xmin=std::min<int32_t>(inst.xmin,v.x);inst.xmax=std::max<int32_t>(inst.xmax,v.x);inst.ymin=std::min<int32_t>(inst.ymin,v.y);inst.ymax=std::max<int32_t>(inst.ymax,v.y);}
        }
        w.vertices+=8;w.triangles+=12;
    }
    return true;
}
bool model_instance_touches_tile(const ModelInstance &inst,int tile_x,int tile_y) {
    if(!inst.any_valid) return false;
    const int32_t x0=tile_x*MODEL_TILE_Q4,y0=tile_y*MODEL_TILE_Q4;
    return !(inst.xmax<x0 || inst.xmin>x0+MODEL_TILE_Q4-1 || inst.ymax<y0 || inst.ymin>y0+MODEL_TILE_Q4-1);
}
bool model_cube_triangles(const Request &r,std::vector<GpuTriangle> &out,Work &w) {
    std::vector<ModelInstance> instances;
    if(!model_instances(r,instances,w)) return false;
    model_vertex_t vertices[8];model_triangle_t triangles[12];model_cube(vertices,triangles);
    out.clear();
    for(const auto &inst:instances) for(const auto &t:triangles) {
        const auto &a=inst.screen[t.i0],&b=inst.screen[t.i1],&c=inst.screen[t.i2];
        if(!(a.valid && b.valid && c.valid)) continue;
        out.push_back({{{a.x,a.y,a.depth},{b.x,b.y,b.depth},{c.x,c.y,c.depth}},t.color});
    }
    return true;
}
fractal_config fractal_view(const Request &r,int tile_x,int tile_y) {
    const float phase=r.frame*0.013f;
    if(fractal_zooms(r)) {
        if(!fractal_request_valid(r))return {};
        const auto z=fractal_zoom(r.frame,r.fractal_scale);
        return {int16_t(z.x0+tile_x*z.step),int16_t(z.y0+tile_y*z.step),uint16_t(z.step),uint16_t(z.step),0,0,
            uint8_t(std::array<int,3>{24,64,128}[r.load]),uint8_t(vivid_fractals?2u:0u)};
    }
    // LIVE Julia only changes its shape.
    const float zoom=r.fractal_live_motion?1.2f:1.f+0.45f*std::sin(phase*0.3f);
    const int step=std::max(1,std::min(int(std::floor(4096.f*3.4f/width/zoom)),int(std::floor(4096.f*6.f/height))));
    const bool julia=r.scene==Scene::Julia;
    if(r.fractal_scale!=1) {
        if(!fractal_request_valid(r))return {};
        // Quantize the LOW-resolution lattice directly, retaining the ideal
        // viewport center. floor(-n/d)=-ceil(n/d), including odd dimensions.
        // This is not a decimation of the already rounded scale1 Q12 image.
        const int scaled_step=std::max(1,std::min(int(std::floor(4096.f*3.4f*r.fractal_scale/width/zoom)),int(std::floor(4096.f*6.f*r.fractal_scale/height))));
        const int64_t divisor=2*r.fractal_scale;
        const int64_t x0=-(int64_t(width)*scaled_step+divisor-1)/divisor+(julia?0:int(std::floor(-0.6f*4096.f)))+int64_t(tile_x)*scaled_step;
        const int64_t y0=-(int64_t(height)*scaled_step+divisor-1)/divisor+int64_t(tile_y)*scaled_step;
        if(scaled_step>32767 || x0 < -32768 || x0>32767 || y0 < -32768 || y0>32767)return {};
        return {int16_t(x0),int16_t(y0),uint16_t(scaled_step),uint16_t(scaled_step),
            int16_t(std::floor((-0.72f+0.08f*std::cos(phase))*4096.f)),
            int16_t(std::floor((0.2f+0.08f*std::sin(phase))*4096.f)),
            uint8_t(std::array<int,3>{24,64,128}[r.load]),uint8_t(unsigned(julia)|(vivid_fractals?2u:0u))};
    }
    return {int16_t(-width/2*step+(julia?0:int(std::floor(-0.6f*4096.f)))+tile_x*step*r.fractal_scale),
        int16_t(-height/2*step+tile_y*step*r.fractal_scale),uint16_t(step*r.fractal_scale),uint16_t(step*r.fractal_scale),
        int16_t(std::floor((-0.72f+0.08f*std::cos(phase))*4096.f)),
        int16_t(std::floor((0.2f+0.08f*std::sin(phase))*4096.f)),
        uint8_t(std::array<int,3>{24,64,128}[r.load]),uint8_t(unsigned(julia)|(vivid_fractals?2u:0u))};
}
struct CpuInteger::Scene2dState {
    scene2d::Scene geometry;
    std::vector<scene2d::Draw> draws;
};
CpuInteger::CpuInteger()=default;
CpuInteger::~CpuInteger()=default;
bool CpuInteger::available(Scene scene) const {
    if(int(scene)<0 || int(scene)>=scene_count) return false;
    return scene!=Scene::Fire || LAB_HAS_FIRE_FIXED;
}
bool CpuInteger::render(const Request &r, Target t, Work &w) {
    if(!fractal_request_valid(r))return false;
    if(r.scene==Scene::Polygon && r.polygon_demo!=PolygonDemo::Cubes && model_scene_enabled())return false;
    if (!t.color || !t.depth || r.load<0 || r.load>=load_count || !available(r.scene)) return false;
    w={};
    if(r.scene==Scene::Particles || r.scene==Scene::Galaxy || r.scene==Scene::Flow) {
        if(!scene2d_) scene2d_=std::make_unique<Scene2dState>();
        auto &s=*scene2d_;
        if(!s.geometry.prepare(r,s.draws,w)) return false;
        std::fill(t.color,t.color+width*height,rgb(5,10,23));
        scene2d::apply(s.draws,t);
        std::fill(t.depth,t.depth+width*height,0);
        return true;
    }
#if LAB_HAS_FIRE_FIXED
    if(r.scene==Scene::Fire) {
        if(!fire_fixed_valid(width,height,r.load)) return false;
        for(int y=0;y<height;++y) for(int x=0;x<width;++x)
            t.color[y*width+x]=fire_fixed_pixel(x,y,width,height,r.frame,r.load);
        std::fill(t.depth,t.depth+width*height,0);
        w.iterations=width*height*std::array<int,3>{2,4,6}[r.load];
        return true;
    }
#endif
    if(r.scene==Scene::Mandelbrot || r.scene==Scene::Julia) {
        const auto config=fractal_view(r);
        if(!fractal_config_valid(&config))return false;
        fractal_sample_work(r,w);
        for(unsigned y=0;y<fractal_source_height(r);++y) for(unsigned x=0;x<fractal_source_width(r);++x) {
            unsigned n;const auto color=fractal_reference_pixel(&config,x,y,&n);w.iterations+=n;
            fractal_sample_store(t,x,y,color,r.fractal_scale);
        }
        std::fill(t.depth,t.depth+width*height,0);
        return true;
    }
    if(r.scene==Scene::Polygon && fast_cpu.on && fast_cpu.both && fast_cpu.scratch && !model_scene_enabled()) {
        static std::vector<GpuTriangle> triangles;static fast_raster::Picture picture;
        if(!cube_triangles(r,triangles,w))return false;
        struct Job {uint16_t *scratch[2],*out;} job{{},t.color};int rows=0;
        for(int core=0;core<2;++core)if(!(job.scratch[core]=fast_cpu.scratch(core,rows)))return false;
        if(!picture.begin(triangles,rgb(5,10,23),rows))return false;
        fast_cpu.both([](void *context,int core) {const auto &j=*static_cast<Job *>(context);picture.work(j.scratch[core],j.out);},&job);
        return true;
    }
    if(r.scene==Scene::Polygon) {
        integer_raster::FrameView target(width,height,t.color,t.depth);target.clear(rgb(5,10,23),0);
        std::vector<GpuTriangle> triangles;
        if(!((model_scene_enabled() && r.polygon_demo==PolygonDemo::Cubes)?model_cube_triangles(r,triangles,w):cube_triangles(r,triangles,w))) return false;
        for(const auto &tri:triangles) target.triangle(tri.v[0],tri.v[1],tri.v[2],tri.color,std::nullopt,false);
        return true;
    }
    integer_raster::FrameView target(width,height,t.color,t.depth);
    std::fill(t.color,t.color+width*height,rgb(5,10,23));
    if (r.scene==Scene::Polygon) std::fill(t.depth,t.depth+width*height,0);
    static constexpr int edges[12][2]={{0,1},{1,3},{3,2},{2,0},{4,5},{5,7},{7,6},{6,4},{0,4},{1,5},{2,6},{3,7}};
    static constexpr int faces[12][3]={{0,1,3},{0,3,2},{4,6,7},{4,7,5},{0,4,5},{0,5,1},{2,3,7},{2,7,6},{0,2,6},{0,6,4},{1,5,7},{1,7,3}};
    const int count=std::array<int,3>{16,64,144}[r.load];
    const int cols=int(std::sqrt(float(count))), rows=(count+cols-1)/cols;
    for (int n=0; n<count; ++n) {
        const float angle=r.frame*0.025f+n*0.17f;
        const float s=std::sin(angle), c=std::cos(angle), s2=std::sin(angle*0.7f), c2=std::cos(angle*0.7f);
        const float cell=std::min(float(width)/cols,float(height)/rows), scale=cell*0.92f;
        integer_raster::Vertex p[8];
        for (int i=0; i<8; ++i) {
            const float x=(i&1)?1.f:-1.f, y=(i&2)?1.f:-1.f, z=(i&4)?1.f:-1.f;
            const float xx=x*c+z*s, zz=-x*s+z*c, yy=y*c2-zz*s2;
            const float camera_depth=4.f+y*s2+zz*c2;
            // This fixed cube scene stays beyond depth 4-sqrt(3)>2.26.
            // It does not expose a general mesh/near-plane clipping API.
            if (!std::isfinite(camera_depth) || camera_depth<=0.f) return false;
            const float px=(n%cols+0.5f)*width/cols+xx*scale/camera_depth;
            const float py=(n/cols+0.5f)*height/rows+yy*scale/camera_depth;
            const auto qx=std::int64_t(std::floor(px*16.f)), qy=std::int64_t(std::floor(py*16.f));
            const auto qz=std::int64_t(std::floor(50000.f/camera_depth));
            if (qx < -32768 || qx > 32767 || qy < -32768 || qy > 32767 || qz<0 || qz>65535) return false;
            p[i]={qx,qy,qz};
        }
        w.vertices+=8;
        if (r.scene==Scene::Wire) {
            for (const auto &e:edges) target.line(p[e[0]],p[e[1]],palette(n+12),std::nullopt,false);
            w.lines+=12;
        } else {
            for (int f=0; f<12; ++f) target.triangle(p[faces[f][0]],p[faces[f][1]],p[faces[f][2]],cube_face_color(n,f),std::nullopt,false);
            w.triangles+=12;
        }
    }
    return true;
}
void Samples::clear() { count_=0; pipeline_sum_=0; }
void Samples::add(double render, double pipeline) {
    if(count_>=render_.size() || !std::isfinite(render) || !std::isfinite(pipeline) || render<0 || pipeline<=0 || pipeline<render) return;
    render_[count_++]=render; pipeline_sum_+=pipeline;
}
Result Samples::finish() const {
    if (!count_) return {};
    auto sorted=render_;
    std::sort(sorted.begin(),sorted.begin()+count_);
    double sum=std::accumulate(sorted.begin(),sorted.begin()+count_,0.0);
    return {true,sum/count_,sorted[size_t(std::ceil(count_*0.95))-1],pipeline_sum_/count_,1000.0*count_/pipeline_sum_,uint32_t(count_)};
}
uint32_t checksum(const uint16_t *p) {
    uint32_t hash=2166136261u;
    for(int i=0;i<width*height;++i) { hash=(hash^uint8_t(p[i]))*16777619u; hash=(hash^uint8_t(p[i]>>8))*16777619u; }
    return hash;
}
} // namespace lab
