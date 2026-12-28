#pragma once
// Showcase meshes: neon city, dancers / robots on a stage.
// Every scene is a pure function of (frame, load) and yields one bounded list of
// flat triangles, so the CPU reference and the FPGA draw exactly the same input.
#include "scene_geometry.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>
namespace lab::demo {
constexpr std::size_t max_triangles=1728;
constexpr float pi=3.14159265f;
struct P {float x,y,z;};
inline P operator+(P a,P b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
inline P operator-(P a,P b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
inline P operator*(P a,float s){return {a.x*s,a.y*s,a.z*s};}
inline float dot(P a,P b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline P cross(P a,P b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
inline float length(P a){return std::sqrt(dot(a,a));}
inline P unit(P a){const float n=length(a);return n>1e-6f?a*(1/n):P{0,1,0};}
inline P mix(P a,P b,float t){return a+(b-a)*t;}
inline float clamp01(float v){return std::min(1.f,std::max(0.f,v));}
inline float smooth(float t){t=clamp01(t);return t*t*(3-2*t);}
inline uint32_t hash(uint32_t a,uint32_t b=0){uint32_t h=a*374761393u+b*668265263u+0x9e3779b9u;h=(h^(h>>13))*1274126177u;return h^(h>>16);}
inline float unit_hash(uint32_t a,uint32_t b=0){return float(hash(a,b)&0xffff)/65535.f;}
using Color=P; // linear 0..1 per channel
inline float unit_range(float v){return __builtin_fminf(1.f,__builtin_fmaxf(0.f,v));} // clamp01 without branches
inline uint16_t pack565(Color c){return uint16_t((int(unit_range(c.x)*31+.5f)<<11)|(int(unit_range(c.y)*63+.5f)<<5)|int(unit_range(c.z)*31+.5f));}
// floor() to a 32-bit integer in one instruction; every caller stays far inside the range.
inline int32_t floor_int(float v){
#if defined(__riscv_flen)
    int32_t i;__asm__("fcvt.w.s %0,%1,rdn":"=r"(i):"f"(v));return i;
#else
    const int32_t i=int32_t(v);return i-(float(i)>v);
#endif
}
// a*b+c rounded once where the processor can, and always rounded twice.
inline float fused(float a,float b,float c){
#if defined(__riscv_flen)
    return __builtin_fmaf(a,b,c);
#else
    return c+a*b;
#endif
}
inline float apart(float a,float b,float c){
    float m=a*b;
#if defined(__riscv_flen)
    __asm__("":"+f"(m));
#endif
    return m+c;
}
// Sines and cosines of the fixed tube and ball divisions. Filled once at run time with the
// same expressions and the same library as before, so every bit stays the same.
struct Circles {
    static constexpr int most=11;
    struct Turn {float c,s;};
    Turn tube[most+1][most+1]{},around[most+1][most+1]{},arc[most+1][most+1]{};
    Circles(){for(int n=3;n<=most;++n)for(int i=0;i<=n;++i){
        const float t=2*pi*(i+.5f)/n,p=2*pi*i/n,q=pi*i/n;
        tube[n][i]={std::cos(t),std::sin(t)};around[n][i]={std::cos(p),std::sin(p)};arc[n][i]={std::cos(q),std::sin(q)};}}
};
inline const Circles &circles(){static const Circles table;return table;}

class Stage {
    static constexpr float near_plane=.3f;
    // A side distance beyond this is certain in spite of rounding (coordinates stay below about 150).
    static constexpr float sure=.01f;
    // A mesh corner. View position and screen position are worked out once, when first needed.
    struct Corner {
        P p,v;int32_t x,y,z;uint32_t planes;uint8_t state;
        Corner(){}
        Corner(P at):p(at),state(0){}
        void set(P at){p=at;state=0;}
    };
    // Builds the triangle straight in the vector's storage.
    struct Made {
        const Corner &a,&b,&c;uint16_t color;
        operator GpuTriangle()const{return {{{a.x,a.y,a.z},{b.x,b.y,b.z},{c.x,c.y,c.z}},color};}
    };
    std::vector<GpuTriangle> &out;
    const Circles &turns=circles();
    int room; // triangles that may still be added
    P eye{},right{},up{},forward{},viewer{};
    float focal=1,gx=1,gy=1,depth_base=30000.f,depth_range=35000.f*near_plane;
    bool mirror=false;
public:
    // The floor never hides an object and a mirrored object never hides a real one.
    enum class Layer {Floor,Mirror,Solid};
    Color ambient{.25f,.25f,.35f},key{1,1,1},rim{0,0,0},fog{0,0,0},floor_tint{0,0,0};
    P key_dir{0,1,0},rim_dir{0,0,1};
    float fog_start=1e9f,fog_end=2e9f,mirror_gain=.35f;
    int bias=0; // depth steps toward the viewer, for decals lying on a surface
    explicit Stage(std::vector<GpuTriangle> &list):out(list),room(int(max_triangles)-int(list.size())){}
    void use(Layer layer){
        mirror=layer==Layer::Mirror;viewer=eye;if(mirror)viewer.y=-viewer.y;
        depth_base=layer==Layer::Floor?100.f:mirror?10000.f:30000.f;
        depth_range=layer==Layer::Floor?9000.f*near_plane:mirror?19000.f*near_plane:35000.f*near_plane;
    }
    void camera(P from,P to,float fov_degrees){
        eye=from;forward=unit(to-from);right=unit(cross({0,1,0},forward));up=cross(forward,right);
        focal=float(height)*.5f/std::tan(fov_degrees*pi/360);
        gx=(width*.5f+40)/focal;gy=(height*.5f+40)/focal;use(Layer::Solid);
    }
    bool full()const{return room<=0;}
    void flat(float x0,float y0,float x1,float y1,float x2,float y2,int z,uint16_t color){
        if(full())return;
        auto q=[](float v){return floor_int(__builtin_fminf(2000.f,__builtin_fmaxf(-2000.f,v))*16);};
        Corner a,b,c;a.x=q(x0);a.y=q(y0);b.x=q(x1);b.y=q(y1);c.x=q(x2);c.y=q(y2);a.z=b.z=c.z=z;add(a,b,c,color);
    }
    void flat(float x0,float y0,float x1,float y1,float x2,float y2,int z,Color c){flat(x0,y0,x1,y1,x2,y2,z,pack565(c));}
    void band(float y0,float y1,int z,Color c){const float w=float(width);const uint16_t color=pack565(c);flat(0,y0,w,y0,w,y1,z,color);flat(0,y0,w,y1,0,y1,z,color);}
    float horizon()const{return height*.5f+focal*forward.y/std::max(.1f,std::sqrt(1-forward.y*forward.y));}
    // True when nothing between these corners can reach the screen. Never true in doubt.
    bool outside(P lo,P hi)const{
        if(mirror){const float y=lo.y;lo.y=-hi.y;hi.y=-y;}
        const P c=(lo+hi)*.5f-eye,e=(hi-lo)*.5f;
        auto reach=[&](P d){return std::fabs(d.x)*e.x+std::fabs(d.y)*e.y+std::fabs(d.z)*e.z;};
        const float z=dot(c,forward)+reach(forward);if(z<near_plane-sure)return true;
        return z*gx-std::fabs(dot(c,right))+reach(right)<-sure || z*gy-std::fabs(dot(c,up))+reach(up)<-sure;
    }
    // glow>0 adds unlit colour. `inside` orients the face outward and enables culling.
    void tri(P a,P b,P c,Color base,float glow=0,const P *inside=nullptr){Corner x(a),y(b),z(c);facet(x,y,z,base,glow,inside);}
    void quad(P a,P b,P c,P d,Color base,float glow=0,const P *inside=nullptr){
        Corner x(a),y(b),z(c),w(d);facet(x,y,z,base,glow,inside);facet(x,z,w,base,glow,inside);
    }
    void box(P lo,P hi,Color base,float glow=0){
        if(full())return;
        static constexpr uint8_t f[6][4]={{0,1,3,2},{4,5,7,6},{0,1,5,4},{2,3,7,6},{0,2,6,4},{1,3,7,5}};
        const P m=(lo+hi)*.5f,d=hi-lo;
        auto v=[&](int i){return P{i&1?hi.x:lo.x,i&2?hi.y:lo.y,i&4?hi.z:lo.z};};
        const float area[3]={d.x*d.y,d.x*d.z,d.y*d.z}; // faces across z, y, x
        Corner corner[8];for(int i=0;i<8;++i)corner[i].set(v(i));
        if(!(lo.x<m.x&&m.x<hi.x&&lo.y<m.y&&m.y<hi.y&&lo.z<m.z&&m.z<hi.z&&area[0]>2e-6f&&area[1]>2e-6f&&area[2]>2e-6f)){
            for(const auto &q:f){facet(corner[q[0]],corner[q[1]],corner[q[2]],base,glow,&m);facet(corner[q[0]],corner[q[2]],corner[q[3]],base,glow,&m);}
            return;
        }
        // A face of an upright box has one non-zero normal component, so the side of the
        // viewer decides, and both halves share one normal.
        const bool seen[6]={viewer.z<lo.z,viewer.z>hi.z,viewer.y<lo.y,viewer.y>hi.y,viewer.x<lo.x,viewer.x>hi.x};
        for(int i=0;i<6;++i)if(seen[i]){
            Corner &a=corner[f[i][0]],&b=corner[f[i][1]],&c=corner[f[i][2]],&e=corner[f[i][3]];
            const int first=reachable(a,b,c),second=reachable(a,c,e);if(!first&&!second)continue;
            const float s=area[i>>1],k=1/std::sqrt(s*s),n=i&1?s*k:-(s*k);
            const Color shade=lit(i<2?P{0,0,n}:i<4?P{0,n,0}:P{n,0,0},base,glow);
            if(first)draw(a,b,c,shade,glow,first);
            if(second)draw(a,c,e,shade,glow,second);
        }
    }
    // Tapered tube with an elliptical section; `side` fixes the wide axis.
    void tube(P a,P b,float ra,float rb,int sides,Color c,float glow=0,P side={1,0,0},float flatness=1,bool caps=true){
        if(full())return;
        const P axis=unit(b-a);P u=side-axis*dot(side,axis);u=length(u)<.05f?unit(cross(axis,{0,0,1})):unit(u);const P v=cross(axis,u);
        const P middle=(a+b)*.5f;Corner ends[2]={a-axis*(ra*.45f),b+axis*(rb*.45f)},ring[2][2];
        for(int i=0;i<=sides;++i){
            const auto &t=turns.tube[sides][i];const P o=u*t.c+v*(t.s*flatness);
            Corner &qa=ring[i&1][0],&qb=ring[i&1][1];qa.set(a+o*ra);qb.set(b+o*rb);
            if(i){
                Corner &pa=ring[~i&1][0],&pb=ring[~i&1][1];
                facet(pa,pb,qb,c,glow,&middle);facet(pa,qb,qa,c,glow,&middle);
                if(caps){facet(ends[0],pa,qa,c,glow,&middle);facet(ends[1],pb,qb,c,glow,&middle);}
            }
        }
    }
    void ball(P o,P r,int around,int stacks,Color c,float glow=0){
        if(full())return;
        Corner rows[2][Circles::most+1];
        for(int j=0;j<=stacks;++j){
            Corner *low=rows[j&1],*high=rows[~j&1];const auto &t=turns.arc[stacks][j];
            for(int i=0;i<=around;++i){const auto &p=turns.around[around][i];low[i].set({o.x+r.x*t.s*p.c,o.y+r.y*t.c,o.z+r.z*t.s*p.s});}
            if(j)for(int i=0;i<around;++i){
                if(j>1)facet(high[i],high[i+1],low[i+1],c,glow,&o);
                if(j<stacks)facet(high[i],low[i+1],low[i],c,glow,&o);
            }
        }
    }
    // The shadow of a rounded rod on the floor, for light from far away along key_dir: a flat
    // hexagon. Shadows share one colour, so where they overlap nothing shows.
    void shadow(P a,P b,float ra,float rb,Color c){
        if(full())return;
        const auto fall=[&](P p){return p-key_dir*(p.y/key_dir.y);};
        a=fall(a);b=fall(b);P d=b-a;d=length(d)<.02f?P{1,0,0}:unit(d);const P n{-d.z,0,d.x};
        Corner v[6]={a-d*ra,a-d*(ra*.4f)+n*ra,b+d*(rb*.4f)+n*rb,b+d*rb,b+d*(rb*.4f)-n*rb,a-d*(ra*.4f)-n*ra};
        for(int i=1;i<5;++i)facet(v[0],v[i],v[i+1],c,1,nullptr);
    }
    // Ribbon facing the viewer.
    void streak(P a,P b,float wa,float wb,Color c,float glow=1){
        const P s=unit(cross(b-a,(a+b)*.5f-viewer));quad(a+s*wa,b+s*wb,b-s*wb,a-s*wa,c,glow);
    }
private:
    Color lit(P n,Color base,float glow)const{
        const float d=std::max(0.f,dot(n,key_dir)),r=std::max(0.f,dot(n,rim_dir));
        const Color light=ambient+key*d+rim*(r*r);
        return {base.x*(light.x*(1-glow)+glow),base.y*(light.y*(1-glow)+glow),base.z*(light.z*(1-glow)+glow)};
    }
    void facet(Corner &a,Corner &b,Corner &c,const Color &base,float glow,const P *inside){
        if(full())return;
        P n;int reach;
        if(inside){
            // Decide from the unnormalised normal. Only a face seen almost exactly edge-on
            // (or a tiny one) needs the normalised value to get the same answer as before.
            const P f=cross(b.p-a.p,c.p-a.p),w=a.p-*inside,q=viewer-a.p;
            const float s=dot(f,w),g=dot(f,q),ff=dot(f,f),limit=ff*1e-10f;
            if(ff>4e-12f && s*s>limit*dot(w,w) && g*g>limit*dot(q,q)){
                if((s<0)==(g>0))return;
                reach=reachable(a,b,c);if(!reach)return;
                const float k=1/std::sqrt(ff);n=f*(s<0?-k:k);
            }else{
                n=unit(f);if(dot(n,w)<0)n=n*-1;
                if(dot(n,q)<=0)return;
                reach=reachable(a,b,c);if(!reach)return;
            }
        }else{
            reach=reachable(a,b,c);if(!reach)return;
            if(glow==1){draw(a,b,c,base,glow,reach);return;} // unlit: the normal does not matter
            n=unit(cross(b.p-a.p,c.p-a.p));if(dot(n,viewer-a.p)<=0)n=n*-1;
        }
        draw(a,b,c,lit(n,base,glow),glow,reach);
    }
    // dot() with the rounding order spelled out, so inlining cannot change it.
    static float along(P a,P b){return fused(a.z,b.z,fused(a.x,b.x,a.y*b.y));}
    void locate(Corner &c)const{
        P p=c.p;if(mirror)p.y=-p.y;
        p=p-eye;c.v={along(p,right),along(p,up),along(p,forward)};c.state=1;c.planes=0;
        const float s[5]={c.v.z-near_plane,c.v.z*gx-c.v.x,c.v.z*gx+c.v.x,c.v.z*gy-c.v.y,c.v.z*gy+c.v.y};
        if(s[0]>=sure && s[1]>=sure && s[2]>=sure && s[3]>=sure && s[4]>=sure)return;
        for(int i=0;i<5;++i)c.planes|=(s[i]<sure?1u<<i:0u)|(s[i]<-sure?256u<<i:0u);
    }
    // 0: certainly off screen, 1: certainly whole, otherwise the planes that may cut it (<<1).
    int reachable(Corner &a,Corner &b,Corner &c)const{
        if(!a.state)locate(a);
        if(!b.state)locate(b);
        if(!c.state)locate(c);
        const unsigned any=a.planes|b.planes|c.planes;
        if(!any)return 1;
        if((a.planes&b.planes&c.planes)>>8)return 0;
        return any&31?int((any&31)<<1):1;
    }
    void project(Corner &c)const{
        const float z=__builtin_fmaxf(near_plane,c.v.z);c.state=2;
        c.x=floor_int((width*.5f+c.v.x/z*focal)*16);c.y=floor_int((height*.5f-c.v.y/z*focal)*16);
        c.z=std::min<int32_t>(65535,int32_t(depth_base+depth_range/z)+bias);
    }
    static bool has_area(const Corner &a,const Corner &b,const Corner &c){return (b.x-a.x)*(c.y-a.y)!=(b.y-a.y)*(c.x-a.x);} // below 2^28
    void add(const Corner &a,const Corner &b,const Corner &c,uint16_t color){--room;out.emplace_back(Made{a,b,c,color});}
    void draw(Corner &a,Corner &b,Corner &c,Color shade,float glow,int reach){
        if(full())return;
        if(reach==1){
            if(a.state<2)project(a);
            if(b.state<2)project(b);
            if(c.state<2)project(c);
            if(!has_area(a,b,c))return;
        }
        if(fog_start<1e8f){ // otherwise too far away to matter: the mix would add zero
            const float distance=length((a.p+b.p+c.p)*(1.f/3)-viewer);
            shade=mix(shade,fog,unit_range((distance-fog_start)/(fog_end-fog_start))*(1-.45f*glow));
        }
        if(mirror)shade=mix(floor_tint,shade,mirror_gain);
        const uint16_t color=pack565(shade);
        if(reach==1)add(a,b,c,color);else clip(a,b,c,color,unsigned(reach)>>1);
    }
    __attribute__((noinline)) void clip(const Corner &a,const Corner &b,const Corner &c,uint16_t color,unsigned planes){
        P poly[9],next[9];int n=3;poly[0]=a.v;poly[1]=b.v;poly[2]=c.v;
        for(int plane=0;plane<5;++plane)if(planes>>plane&1){
            // The board's compiler has always fused these products except at the start of an
            // edge on the last two planes. Kept as it was, so the cut points stay the same.
            const float g=plane<3?gx:gy;const bool split=plane>2;
            auto side=[&](const P &p,bool start){
                if(plane==0)return p.z-near_plane;
                const float o=plane&1?-(plane<3?p.x:p.y):plane<3?p.x:p.y;
                return start&&split?apart(p.z,g,o):fused(p.z,g,o);
            };
            int m=0;
            for(int i=0;i<n;++i){
                const P &p=poly[i],&q=poly[i+1==n?0:i+1];const float sp=side(p,true),sq=side(q,false);
                if(sp>=0)next[m++]=p;
                if((sp>=0)!=(sq>=0))next[m++]=mix(p,q,sp/(sp-sq));
            }
            n=m;if(n<3)return;std::copy(next,next+n,poly);
        }
        Corner v[9];for(int i=0;i<n;++i){v[i].v=poly[i];project(v[i]);}
        for(int i=1;i+1<n;++i)if(!full() && has_area(v[0],v[i],v[i+1]))add(v[0],v[i],v[i+1],color);
    }
};

inline void city(int load,uint32_t frame,std::vector<GpuTriangle> &out,unsigned effects=0,float part=0){
    Stage s(out);const float at=float(frame%14400)+part,travel=at*.085f,t=(float(frame)+part)*.045f;
    s.camera({.55f*std::sin(t*.21f),1.55f+.25f*std::sin(t*.17f),travel},{.25f*std::sin(t*.21f+.6f),2.15f,travel+8},62);
    const float hz=s.horizon();
    static constexpr Color sky[8]={{.035f,.02f,.12f},{.07f,.03f,.20f},{.14f,.04f,.29f},{.26f,.06f,.37f},{.44f,.09f,.42f},{.66f,.15f,.42f},{.88f,.28f,.38f},{1,.50f,.36f}};
    for(int i=0;i<8;++i)s.band(hz*(i?std::pow(i/8.f,.8f):0),i==7?float(height):hz*std::pow((i+1)/8.f,.8f),1,sky[i]);
    // Low striped sun.
    const float sx=width*.5f,radius=height*.27f,sy=hz-radius*.42f;
    for(int i=0;i<14;++i){
        const float a=-std::cos(pi*i/14),b=a+(-std::cos(pi*(i+1)/14)-a)*(i<6?1.f:1.f-.06f*(i-5));
        const float xa=std::sqrt(std::max(0.f,1-a*a))*radius,xb=std::sqrt(std::max(0.f,1-b*b))*radius,ya=sy+a*radius,yb=sy+b*radius;
        const Color c=mix({1,.93f,.52f},{1,.22f,.50f},i/13.f);
        s.flat(sx-xa,ya,sx+xa,ya,sx+xb,yb,3,c);s.flat(sx-xa,ya,sx+xb,yb,sx-xb,yb,3,c);
    }
    s.ambient={.34f,.26f,.52f};s.key={.75f,.32f,.36f};s.key_dir=unit({0,.35f,-1});s.rim={.20f,.55f,.95f};s.rim_dir=unit({0,.2f,1});
    s.fog={.60f,.16f,.42f};s.floor_tint={.055f,.035f,.10f};s.mirror_gain=.42f;
    const int rows=std::array<int,3>{9,12,15}[load];const float pitch=3.4f;
    s.fog_start=pitch*rows*.35f;s.fog_end=pitch*rows*1.15f;
    if(effects&Request::without_fog)s.fog_start=1e9f;
    s.use(Stage::Layer::Floor);
    s.quad({-60,0,travel-1},{60,0,travel-1},{60,0,travel+90},{-60,0,travel+90},{.05f,.035f,.10f},.9f);
    s.bias=8;
    for(int side:{-1,1})s.quad({side*2.05f,0,travel},{side*2.12f,0,travel},{side*2.12f,0,travel+60},{side*2.05f,0,travel+60},{.10f,.85f,1},1);
    const int first=int(std::floor(travel/pitch));
    for(int i=0;i<rows*2;++i){const float z=(first+i*.5f)*pitch;s.quad({-.035f,0,z},{.035f,0,z},{.035f,0,z+.8f},{-.035f,0,z+.8f},{1,.85f,.45f},1);}
    s.bias=0;
    static constexpr Color neon[5]={{1,.18f,.62f},{.12f,.90f,1},{1,.72f,.20f},{.62f,.32f,1},{.25f,1,.62f}};
    auto building=[&](int row,int side,int column,bool mirrored){
        const uint32_t id=uint32_t(row)*8u+unsigned(side>0)*4u+unsigned(column);const float a=unit_hash(id,1),b=unit_hash(id,2);
        const float x0=column?5.7f:2.75f,w=column?2.9f:2.2f+.5f*b,z0=row*pitch+.2f,z1=z0+pitch*(.68f+.2f*a);
        const float top=column?5.5f+7.5f*a:2.1f+4.6f*a*a+1.2f*b;
        const float ahead=z0-travel;if(z1<travel+.2f || s.full())return;
        s.use(mirrored?Stage::Layer::Mirror:Stage::Layer::Solid);s.bias=0;
        const float xa=side>0?x0:-(x0+w),xb=xa+w;
        if(s.outside({xa-.5f,0,z0-.1f},{xb+.5f,top+1.8f,z1+.1f}))return; // roof, sign and neon edges included
        const Color wall=mix({.13f,.12f,.27f},{.25f,.15f,.36f},b);
        s.box({xa,0,z0},{xb,top,z1},wall);
        if(!column && a>.35f)s.box({xa+w*.2f,top,z0+.35f},{xb-w*.2f,top+.7f+b,z1-.35f},wall*1.15f);
        const Color c=neon[hash(id,3)%5];const float street=side*x0;
        s.bias=5;
        const int floors=mirrored?2:ahead<pitch*3?6:ahead<pitch*6?4:2;
        for(int f=0;f<floors;++f){
            const float y=.75f+(top-1.f)*f/floors,h=std::min(.24f,(top-1.f)/floors*.42f);
            const uint32_t k=hash(id,20u+unsigned(f));const Color lit=k&3?mix({1,.74f,.38f},{1,.92f,.70f},b):Color{.45f,.80f,1};
            const float l=.12f+.25f*float((k>>4)&3)/3,r=.88f-.3f*float((k>>6)&3)/3;
            if(!column || !mirrored){
                s.quad({xa+w*l,y,z0},{xa+w*r,y,z0},{xa+w*r,y+h,z0},{xa+w*l,y+h,z0},lit,1); // facing us
                const float d=z1-z0;if(!column)s.quad({street,y,z0+d*l},{street,y,z0+d*r},{street,y+h,z0+d*r},{street,y+h,z0+d*l},lit*.85f,1);
            }
        }
        if(!column){
            s.streak({street,top,z0},{street,top,z1},.03f,.03f,c,1);s.streak({xa,top,z0},{xb,top,z0},.03f,.03f,c,1);
            if(hash(id,5)%3==0){ // hanging sign
                const float y=.9f+.8f*b,q=street-side*.42f;s.bias=0;
                s.box({std::min(street,q),y,z0+.55f},{std::max(street,q),y+1.25f,z0+.63f},{.10f,.05f,.16f},.4f);
                s.bias=6;const float l=std::min(street,q)+.06f,r=std::max(street,q)-.06f;
                for(int n=0;n<3;++n)s.quad({l,y+.12f+n*.37f,z0+.55f},{r,y+.12f+n*.37f,z0+.55f},{r,y+.36f+n*.37f,z0+.55f},{l,y+.36f+n*.37f,z0+.55f},(hash(id,40u+unsigned(n))&1)?c:neon[(hash(id,3)+2)%5],1);
            }
        }
    };
    auto car=[&](int n,bool mirrored){
        const int dir=n&1?-1:1;const float span=pitch*rows,speed=dir>0?.155f:-.13f;
        float z=std::fmod(n*7.3f+at*(speed-.085f),span);if(z<0)z+=span;z+=travel+1.2f;
        const float x=-dir*(n%4<2?.72f:1.45f);s.use(mirrored?Stage::Layer::Mirror:Stage::Layer::Solid);s.bias=0;
        if(s.full() || s.outside({x-.35f,0,z-1.8f},{x+.35f,.6f,z+1.25f}))return;
        const Color paint=neon[unsigned(n)%5]*.55f;
        s.box({x-.27f,.10f,z},{x+.27f,.33f,z+1.15f},paint);s.box({x-.21f,.33f,z+.28f},{x+.21f,.52f,z+.85f},{.06f,.07f,.14f});
        s.bias=5;const Color lamp=dir>0?Color{1,.10f,.16f}:Color{1,.97f,.82f};
        s.quad({x-.25f,.20f,z},{x-.08f,.20f,z},{x-.08f,.28f,z},{x-.25f,.28f,z},lamp,1);s.quad({x+.08f,.20f,z},{x+.25f,.20f,z},{x+.25f,.28f,z},{x+.08f,.28f,z},lamp,1);
        if(!mirrored){s.use(Stage::Layer::Floor);s.bias=9;const float l=dir>0?1.7f:1.1f;
            for(int e:{-1,1})s.tri({x+e*.2f,0,z},{x+e*.12f,0,z},{x+e*.16f,0,z-l},lamp*.8f,1);}
    };
    const int cars=std::array<int,3>{6,9,12}[load];
    for(int n=0;n<cars;++n)car(n,false);
    for(int i=0;i<rows;++i)for(int side:{-1,1})building(first+i,side,0,false);
    for(int i=0;i<rows;++i)for(int side:{-1,1})building(first+i,side,1,false);
    if(effects&Request::without_reflections)return;
    for(int n=0;n<cars;++n)car(n,true);
    for(int i=0;i<rows/2;++i)for(int side:{-1,1})building(first+i,side,0,true);
}

// Two-bone reach: returns the middle joint, bent toward `pole`.
inline P bend(P a,P &b,float la,float lb,P pole){
    P d=b-a;float n=length(d);const float reach=(la+lb)*.998f;if(n>reach){d=d*(reach/n);b=a+d;n=reach;}
    const P axis=unit(d);const float along=(la*la-lb*lb+n*n)/(2*std::max(n,.01f)),off=std::sqrt(std::max(0.f,la*la-along*along));
    P side=pole-axis*dot(pole,axis);return a+axis*along+unit(side)*off;
}
struct Pose {P hips,chest,head,foot[2],hand[2];float twist,lean;};
inline Pose blend(const Pose &a,const Pose &b,float t){
    Pose r;r.hips=mix(a.hips,b.hips,t);r.chest=mix(a.chest,b.chest,t);r.head=mix(a.head,b.head,t);r.twist=a.twist+(b.twist-a.twist)*t;r.lean=a.lean+(b.lean-a.lean)*t;
    for(int i=0;i<2;++i){r.foot[i]=mix(a.foot[i],b.foot[i],t);r.hand[i]=mix(a.hand[i],b.hand[i],t);}
    return r;
}
// Four moves, in body space (x right, y up, z back). `b` counts beats.
inline Pose move(int kind,float b){
    const float s=std::sin(b*pi),c=std::cos(b*pi),bounce=std::fabs(s);Pose p{};
    auto step=[&](int i,float x,float y,float z){p.foot[i]={x,y,z};};
    if(kind==0){ // side groove, alternating arm punches upward
        p.hips={.17f*s,.90f-.07f*bounce,0};p.chest={.09f*s,1.36f-.06f*bounce,-.02f};p.twist=.45f*s;p.lean=-.16f*s;
        step(0,-.25f,.05f*std::max(0.f,s),0);step(1,.25f,.05f*std::max(0.f,-s),0);
        p.hand[0]={-.42f,s>0?1.36f+.62f*s:1.12f,-.22f};p.hand[1]={.42f,s<0?1.36f-.62f*s:1.12f,-.22f};
    }else if(kind==1){ // body wave with wide floating arms
        const float w=std::sin(b*pi*.5f);
        p.hips={.10f*w,.86f+.05f*c,.09f*c};p.chest={-.06f*w,1.33f+.04f*c,-.08f*c};p.twist=.25f*w;p.lean=.18f*w;
        step(0,-.33f,0,.02f);step(1,.33f,0,-.02f);
        for(int i=0;i<2;++i){const float e=i?1.f:-1.f;p.hand[i]={e*.74f,1.34f+.34f*std::sin(b*pi*.5f+e*1.4f),-.12f+.14f*c};}
    }else if(kind==2){ // running man, knee lifts and pumping arms
        p.hips={.03f*s,.94f-.05f*std::fabs(c),0};p.chest={.02f*s,1.41f-.04f*std::fabs(c),-.07f};p.twist=.30f*s;p.lean=0;
        step(0,-.13f,.40f*std::max(0.f,s),-.26f*std::max(0.f,s)+.22f*std::max(0.f,-s));step(1,.13f,.40f*std::max(0.f,-s),-.26f*std::max(0.f,-s)+.22f*std::max(0.f,s));
        p.hand[0]={-.30f,1.12f-.24f*s,-.34f+.10f*s};p.hand[1]={.30f,1.12f+.24f*s,-.34f-.10f*s};
    }else{ // disco point: one hand to the sky, hip out
        const float w=s>0?std::sqrt(s):-std::sqrt(-s);
        p.hips={-.17f*w,.89f-.03f*bounce,0};p.chest={.05f*w,1.36f,-.02f};p.twist=-.35f*w;p.lean=.24f*w;
        step(0,-.32f,0,0);step(1,.32f,0,0);
        p.hand[0]={-.30f-.34f*(1-w)*.5f,1.02f+.92f*(1-w)*.5f,-.18f};p.hand[1]={.30f+.34f*(1+w)*.5f,1.02f+.92f*(1+w)*.5f,-.18f};
    }
    p.head=p.chest+P{-.05f*p.lean,.292f,-.03f+.03f*c};return p;
}
struct Look {Color skin,top,pants,shoe,hair,accent;};
// shade: only the shadow on the floor, in this colour.
inline void figure(Stage &s,P at,float heading,float beat,const Look &look,bool robot,bool simple,const Color *shade=nullptr){
    const float bar=beat*.125f;const int kind=int(std::floor(bar));const float phase=bar-std::floor(bar);
    Pose p=move(kind&3,beat);if(phase>.88f)p=blend(p,move((kind+1)&3,beat),smooth((phase-.88f)/.12f));
    const float ch=std::cos(heading),sh=std::sin(heading);
    auto turn=[&](P v){return P{v.x*ch+v.z*sh,v.y,-v.x*sh+v.z*ch};};
    auto world=[&](P v){return at+turn(v);};
    const float cw=std::cos(p.twist),sw=std::sin(p.twist);
    auto yaw=[&](float x,float y,float z){return P{x*cw+z*sw,y,-x*sw+z*cw};};
    const int n=robot?4:simple?5:7;const P across=turn(yaw(1,0,0)),front=turn(yaw(0,0,-1));
    const P hips=world(p.hips),chest=world(p.chest),head=world(p.head),waist=mix(hips,chest,.42f)+front*.01f;
    const float wide=robot?1.18f:1;
    if(shade){
        s.shadow(hips+P{0,-.07f,0},chest+P{0,.08f,0},.15f*wide,.18f*wide,*shade);s.shadow(head+P{0,-.05f,0},head+P{0,.08f,0},.12f,.12f,*shade);
        for(int i=0;i<2;++i){ // the same joints as below
            const float e=i?1.f:-1.f,thick=robot?1.25f:1;
            const P hip=hips+turn(yaw(e*.10f,-.05f,0));P ankle=world(p.foot[i]+P{0,.09f,0});const P knee=bend(hip,ankle,.43f,.42f,front+across*(e*.25f));
            s.shadow(hip,knee,.092f*thick,.062f*thick,*shade);s.shadow(knee,ankle,.064f*thick,.05f*thick,*shade);
            s.shadow(ankle+P{0,-.035f,0}-front*.05f,ankle+P{0,-.055f,0}+front*.15f,.052f*thick,.045f*thick,*shade);
            const P shoulder=chest+turn(yaw(e*.205f*wide,.055f+e*-.10f*p.lean,0));P hand=world(p.hand[i]);
            const P elbow=bend(shoulder,hand,.29f,.27f,P{0,-1,0}+across*(e*.8f)-front*.35f);
            s.shadow(shoulder,elbow,.060f*thick,.044f*thick,*shade);s.shadow(elbow,hand,.043f*thick,.045f*thick,*shade);
        }
        return;
    }
    // torso: pelvis, waist, ribcage, shoulders
    s.tube(hips+P{0,-.07f,0},waist,.165f*wide,.125f*wide,n+1,look.pants,0,across,.72f);
    s.tube(waist,chest,.128f*wide,.185f*wide,n+1,look.top,0,across,.68f);
    s.tube(chest,chest+P{0,.115f,0},.185f*wide,.10f*wide,n+1,look.top*1.06f,0,across,.66f);
    s.tube(chest+P{0,.10f,0},head+P{0,-.06f,0},.055f,.05f,robot?4:5,robot?look.accent:look.skin,robot?.8f:0,across,1,false);
    if(robot){
        const P m=chest+front*.13f;s.ball(m,{.055f,.055f,.055f},6,4,look.accent,1);
        s.tube(head+P{0,-.10f,0},head+P{0,.15f,0},.135f,.115f,6,look.skin,0,across,1);
        const P v=head+front*.125f+P{0,.045f,0};s.quad(v-across*.10f+P{0,-.03f,0},v+across*.10f+P{0,-.03f,0},v+across*.085f+P{0,.035f,0},v-across*.085f+P{0,.035f,0},look.accent,1);
        for(int e:{-1,1})s.tube(head+across*(e*.12f)+P{0,.05f,0},head+across*(e*.15f)+P{0,.30f,.04f},.018f,.008f,4,look.accent,.8f);
    }else{
        s.ball(head+P{0,.02f,0},{.098f,.130f,.108f},simple?6:8,simple?4:6,look.skin);
        s.ball(head+P{0,.062f,0}-front*.026f,{.119f,.122f,.122f},simple?6:8,simple?4:5,look.hair);
        const P tail=head-front*.13f+P{0,.08f,0};s.tube(tail,tail-front*(.12f+.03f*std::sin(beat*pi))+across*(.10f*std::sin(beat*pi-.8f))+P{0,-.30f,0},.055f,.018f,5,look.hair);
        const P v=head+front*.104f+P{0,.012f,0};s.quad(v-across*.082f+P{0,-.02f,0},v+across*.082f+P{0,-.02f,0},v+across*.082f+P{0,.024f,0},v-across*.082f+P{0,.024f,0},look.accent,.9f);
    }
    for(int i=0;i<2;++i){
        const float e=i?1.f:-1.f;const float thick=robot?1.25f:1;
        const P hip=hips+turn(yaw(e*.10f,-.05f,0));P ankle=world(p.foot[i]+P{0,.09f,0});
        const P knee=bend(hip,ankle,.43f,.42f,front+across*(e*.25f));
        s.tube(hip,knee,.092f*thick,.062f*thick,n,look.pants,0,across);s.tube(knee,ankle,.064f*thick,.042f*thick,n,look.pants*.92f,0,across);
        s.tube(ankle+P{0,-.035f,0}-front*.05f,ankle+P{0,-.055f,0}+front*.15f,.052f*thick,.038f*thick,robot?4:5,look.shoe,.25f,across,.7f);
        const P shoulder=chest+turn(yaw(e*.205f*wide,.055f+e*-.10f*p.lean,0));P hand=world(p.hand[i]);
        const P elbow=bend(shoulder,hand,.29f,.27f,P{0,-1,0}+across*(e*.8f)-front*.35f);
        if(robot)s.ball(shoulder,{.095f,.095f,.095f},6,4,look.top);
        s.tube(shoulder,elbow,.060f*thick,.044f*thick,n-1,look.top,0,front);s.tube(elbow,hand,.043f*thick,.030f*thick,n-1,robot?look.pants:look.skin,0,front);
        s.ball(hand,{.043f*thick,.05f*thick,.043f*thick},5,3,robot?look.accent:look.skin,robot?.6f:0);
    }
}
inline void dance(bool robot,int load,uint32_t frame,std::vector<GpuTriangle> &out,unsigned effects=0,float part=0){
    Stage s(out);const float beat=(float(frame%7200)+part)*.075f,t=(float(frame)+part)*.012f;const int count=std::array<int,3>{1,3,5}[load];
    const float back=count==1?2.75f:count==3?3.7f:4.5f,swing=.42f*std::sin(t*.7f);
    s.camera({back*std::sin(swing),1.28f+.22f*std::sin(t*.5f),-back*std::cos(swing)},{0,.98f,0},count==1?47:45);
    static constexpr Color sky[6]={{.02f,.015f,.06f},{.035f,.02f,.10f},{.06f,.025f,.16f},{.10f,.03f,.23f},{.16f,.04f,.31f},{.25f,.06f,.40f}};
    const float hz=s.horizon();for(int i=0;i<6;++i)s.band(hz*i/6,i==5?float(height):hz*(i+1)/6,1,sky[i]);
    const float pulse=std::exp(-3.2f*(beat-std::floor(beat)));
    // light beams behind the stage
    static constexpr Color lamp[4]={{.95f,.15f,.55f},{.10f,.70f,1},{.55f,.25f,1},{1,.55f,.15f}};
    for(int i=0;i<4;++i){
        const float x=width*(.14f+.24f*i),a=.55f*std::sin(t*2.1f+i*1.7f),d=height*.95f,w=height*.10f;
        s.flat(x-3,0,x+3,0,x+d*a+w,d,2+i,mix(sky[3],lamp[i],.22f+.14f*pulse));s.flat(x-3,0,x+d*a+w,d,x+d*a-w,d,2+i,mix(sky[3],lamp[i],.22f+.14f*pulse));
    }
    s.ambient={.30f,.27f,.42f};s.key={.85f,.78f,.72f};s.key_dir=unit({.45f,.75f,-.8f});s.rim={.95f,.25f,.85f};s.rim_dir=unit({-.9f,.25f,.35f});
    s.floor_tint={.05f,.03f,.11f};s.mirror_gain=.38f;
    const bool shadows=effects&Request::shadows;
    if(effects&Request::moving_light){ // the key light walks around the stage and changes its colour
        const float a=t*1.1f,at=t*.35f,part=at-std::floor(at);const int k=int(std::floor(at));
        s.key_dir=unit({.80f*std::sin(a),1.25f,-.95f-.25f*std::cos(a*.7f)});
        s.key=mix({.90f,.84f,.78f},mix(lamp[k&3],lamp[(k+1)&3],smooth(part)),.38f)*1.30f;
    }
    // A shadow needs a floor that has some light to lose.
    const Color ground=shadows?Color{.13f,.10f,.24f}:Color{.05f,.03f,.11f};
    if(shadows)s.floor_tint={.11f,.08f,.20f};
    s.use(Stage::Layer::Floor);
    s.quad({-14,0,-9},{14,0,-9},{14,0,12},{-14,0,12},ground,.95f);
    s.bias=8;const int tiles=load?5:4;const float size=.8f;
    float crest[5][5]; // cube of the wave, or -1 outside the round floor
    for(int z=0;z<tiles;++z)for(int x=0;x<=z;++x){
        const float r=std::sqrt((x+.5f)*(x+.5f)+(z+.5f)*(z+.5f));float &c=crest[z][x];
        if(r>tiles)c=-1;else{const float wave=.5f+.5f*std::sin(r*1.5f-beat*pi*.5f);c=std::pow(wave,3.f);}
        crest[x][z]=c;
    }
    for(int z=-tiles;z<tiles;++z)for(int x=-tiles;x<tiles;++x){
        const float cube=crest[z<0?-z-1:z][x<0?-x-1:x];if(cube<0)continue;
        const float spark=unit_hash(uint32_t((x+8)*31+z+8),uint32_t(beat));
        const float g=cube*.55f+(spark>.86f?.45f*pulse+.12f:0.f);if(g<.05f)continue;
        const Color c=mix(ground,lamp[hash(uint32_t((x+8)*31+z+8),7)&3],g);const float a=x*size+.03f,b=(x+1)*size-.03f,q=z*size+.03f,w=(z+1)*size-.03f;
        s.quad({a,0,q},{b,0,q},{b,0,w},{a,0,w},c,1);
    }
    s.bias=0;
    static constexpr Look people[5]={
        {{.96f,.72f,.56f},{.98f,.20f,.46f},{.12f,.13f,.26f},{.95f,.97f,1},{.20f,.10f,.16f},{.15f,.95f,1}},
        {{.78f,.52f,.38f},{.10f,.76f,.88f},{.20f,.17f,.34f},{1,.80f,.25f},{.10f,.08f,.12f},{1,.35f,.65f}},
        {{.98f,.80f,.66f},{1,.72f,.18f},{.14f,.20f,.36f},{.30f,.95f,.85f},{.62f,.32f,.16f},{.35f,1,.70f}},
        {{.62f,.40f,.30f},{.58f,.36f,1},{.16f,.14f,.28f},{1,.35f,.55f},{.07f,.06f,.10f},{1,.80f,.30f}},
        {{.92f,.68f,.52f},{.25f,.92f,.58f},{.13f,.15f,.30f},{.95f,.95f,1},{.35f,.18f,.10f},{.65f,.45f,1}}};
    static constexpr Look machines[5]={
        {{.82f,.87f,.95f},{.70f,.78f,.90f},{.25f,.30f,.42f},{.15f,.18f,.26f},{0,0,0},{.10f,.95f,1}},
        {{.95f,.60f,.25f},{.95f,.50f,.18f},{.24f,.25f,.32f},{.15f,.15f,.20f},{0,0,0},{1,.90f,.30f}},
        {{.55f,.45f,.95f},{.50f,.38f,.92f},{.22f,.20f,.36f},{.14f,.12f,.22f},{0,0,0},{1,.30f,.75f}},
        {{.90f,.25f,.32f},{.86f,.20f,.28f},{.26f,.24f,.30f},{.15f,.14f,.18f},{0,0,0},{1,.95f,.80f}},
        {{.30f,.80f,.60f},{.24f,.74f,.55f},{.20f,.28f,.30f},{.12f,.17f,.19f},{0,0,0},{.60f,1,.40f}}};
    static constexpr P place[5]={{0,0,0},{-1.15f,0,.55f},{1.15f,0,.55f},{-2.15f,0,1.25f},{2.15f,0,1.25f}};
    if(shadows){
        const Color dark{.03f,.02f,.07f};s.use(Stage::Layer::Floor);s.bias=16;
        for(int i=0;i<count;++i)figure(s,place[i],.35f*std::sin(beat*.25f+i),beat-i*.06f,robot?machines[i]:people[i],robot,true,&dark);
        s.bias=0;
    }
    for(int pass=0;pass<(effects&Request::without_reflections?1:2);++pass)for(int i=0;i<count;++i){
        if(pass && i>(shadows && count>3?1:2))continue; // stays below max_triangles
        s.use(pass?Stage::Layer::Mirror:Stage::Layer::Solid);
        figure(s,place[i],.35f*std::sin(beat*.25f+i),beat-i*.06f,robot?machines[i]:people[i],robot,pass||count>3||(count==3&&i));
    }
}

inline bool build(const Request &r,std::vector<GpuTriangle> &out,Work &w){
    if(r.load<0 || r.load>=load_count)return false;
    out.clear();out.reserve(max_triangles);const float part=r.part*.125f;
    if(r.polygon_demo==PolygonDemo::City)city(r.load,r.frame,out,r.effects,part);
    else if(r.polygon_demo==PolygonDemo::Dancer || r.polygon_demo==PolygonDemo::Robot)dance(r.polygon_demo==PolygonDemo::Robot,r.load,r.frame,out,r.effects,part);
    else return false;
    w.triangles=uint32_t(out.size());w.vertices=w.triangles*3;return true;
}
}
