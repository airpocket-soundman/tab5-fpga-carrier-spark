#pragma once
// Scenes given to ShapoGFX the way it is meant to be used: meshes, materials, lights and a
// camera, with all vertex work left to the library. City is the neon city of
// demo_scenes.hpp rebuilt so that every triangle has one flat colour (the FPGA can draw it);
// Gallery shows what only the library draws: smooth shading, textures, a mirror map, fog,
// translucency, lines and points. Lab* feed the finished triangles of the existing demos.
// Portable: the PC test runs the same code.
#include "demo_scenes.hpp"
#include "sgfx_tap.hpp"
#include "shapoco/gfx3d/gfx3d.hpp"
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
namespace lab::sgfx {
namespace g3=shapoco::gfx3d;
namespace g2=shapoco::gfx2d;
enum class SceneId {City,Gallery,LabCity,LabDancer,LabRobot,LabWind};
constexpr int scene_total=6;
inline const char *scene_name(SceneId s) {
    static constexpr const char *names[scene_total]={"city","gallery","lab_city","lab_dancer","lab_robot","lab_wind"};return names[int(s)];
}
using demo::hash;using demo::unit_hash;using demo::mix;using demo::pi;using C=demo::P;
using demo::operator+;using demo::operator-;using demo::operator*;
// A second core that helps to build. start() lets it run work(argument), wait() returns when
// it is done. The picture does not depend on who built what: see Graphics3D::joinPart().
struct Team {
    static constexpr int max_jobs=128;
    void *context=nullptr;
    void (*start)(void *context,void (*work)(void *),void *argument)=nullptr;
    void (*wait)(void *context)=nullptr;
    void *work=nullptr;std::size_t record_bytes=0; // Graphics3D::partBytes(); share of the triangle buffer
    Capture *capture=nullptr,*part_capture=nullptr; // of both sides; null: no tap
    int most=max_jobs; // the most jobs of the second core in one go (for tests)
    g3::Graphics3D part;
    uint32_t helped=0,jobs=0; // since the last build began
};
class Scenes {
public:
    using Allocate=void *(*)(std::size_t);
    static constexpr float clear[3]={0,8/255.f,16/255.f};
    bool prepare(Allocate allocate,SceneId id) {
        take=allocate;
        if(!quads) {
            quads=make<uint16_t>(max_quads*6);turned=make<uint16_t>(max_quads*6);
            for(auto &p:pens) {p.loose=make<g3::Vertex>(max_loose);p.scratch=make<uint16_t>(max_loose);if(!p.loose || !p.scratch)return false;}
            if(!quads || !turned)return false;
            for(int q=0;q<max_quads;++q) {
                static constexpr uint8_t k[6]={0,1,2,0,2,3},r[6]={0,2,1,0,3,2};
                for(int i=0;i<6;++i) {quads[q*6+i]=uint16_t(q*4+k[i]);turned[q*6+i]=uint16_t(q*4+r[i]);}
            }
        }
        if(id==SceneId::City && !blocks) {
            blocks=make<Block>(block_total);cars=make<g3::PackedVertex>(car_quads*4);
            if(!blocks || !cars)return false;
            for(int i=0;i<block_total;++i)blocks[i].key=-1;
            build_car();
        }
        if(id==SceneId::Gallery && !tiles.pixels) {if(!paint())return false;}
        if(int(id)>=int(SceneId::LabCity) && !corners) {
            corners=make<g3::Vertex>(demo::max_triangles*3);counting=make<uint16_t>(demo::max_triangles*3);
            if(!corners || !counting)return false;
            for(unsigned i=0;i<demo::max_triangles*3;++i)counting[i]=uint16_t(i);
        }
        return true;
    }
    // frame: demo time in 1/30 s, not necessarily whole.
    void build(g3::Graphics3D &g,SceneId id,int load,double frame,Team *helper=nullptr) {
        g.beginScene();team=helper;pens[0].g=&g;
        if(team) {
            team->helped=team->jobs=0;pens[1].g=&team->part;
            if(!g.openPart(team->part,team->work,team->record_bytes))team=nullptr;
        }
g.setClearColor({clear[0],clear[1],clear[2],1});g.loadIdentity();g.setDepthBias(0);
        g.disableFog();g.disableParallelLight();
        if(id==SceneId::City)city(g,load,frame);
        else if(id==SceneId::Gallery)gallery(g,load,frame);
        else lab_list(g,id,load,uint32_t(frame));
        g.endScene();
    }
private:
    static constexpr int max_quads=600,max_loose=2400;
    Allocate take=nullptr;
    template<class T> T *make(std::size_t n) {auto *p=static_cast<T *>(take(sizeof(T)*n));if(p)std::memset(static_cast<void *>(p),0,sizeof(T)*n);return p;}
    uint16_t *quads=nullptr,*turned=nullptr;Team *team=nullptr;
    g3::Vertex *corners=nullptr;uint16_t *counting=nullptr;std::vector<GpuTriangle> list;

    static g2::Color rgb(C c) {
        auto b=[](float v){return uint32_t(demo::unit_range(v)*255+.5f);};return 0xff000000u|b(c.x)<<16|b(c.y)<<8|b(c.z);
    }
    static g3::Material plain(C ambient,C diffuse={0,0,0}) {
        g3::Material m{};m.ambient={ambient.x,ambient.y,ambient.z,1};m.diffuse={diffuse.x,diffuse.y,diffuse.z,1};m.blendMode=g2::BlendMode::NONE;return m;
    }
    // Vertices computed for one frame; read by putPrimitive() and free again after it.
    // One for each core that builds.
    struct Pen {
        g3::Graphics3D *g=nullptr;g3::Vertex *loose=nullptr;uint16_t *scratch=nullptr;int loose_count=0;
        void corner(float x,float y,float z,g2::Color c,float u=0,float v=0) {
            if(loose_count>=max_loose)return;
            auto &o=loose[loose_count++];o.position={x,y,z};o.normal={0,1,0};o.uv={u,v};o.color=c;
        }
        void patch(float x0,float y0,float x1,float y1,float x2,float y2,float x3,float y3,g2::Color c) { // on the screen
            corner(x0,y0,0,c);corner(x1,y1,0,c);corner(x2,y2,0,c);corner(x3,y3,0,c);
        }
        void ground(float x0,float z0,float x1,float z1,float x2,float z2,float x3,float z3,C c) {
            const auto k=rgb(c);corner(x0,0,-z0,k);corner(x1,0,-z1,k);corner(x2,0,-z2,k);corner(x3,0,-z3,k);
        }
        void put(const uint16_t *index,int n,const g3::Material &m,g3::PrimitiveType type=g3::PrimitiveType::TRIANGLES) {
            g3::VertexBuffer vb{};vb.vertexCount=uint16_t(loose_count);vb.vertices=loose;
            g3::Primitive p{};p.type=type;p.indexCount=uint16_t(n);p.vertexBuffer=&vb;p.indices=index;p.material=&m;g->putPrimitive(p);loose_count=0;
        }
        // The quads collected so far, each corner with its own colour, unlit, both sides.
        void flush(const uint16_t *quads) {
            if(!loose_count)return;
            g3::Material m=plain({1,1,1});m.flags=g3::MaterialFlags::VERTEX_COLOR|g3::MaterialFlags::DOUBLE_SIDED;
            put(quads,loose_count/4*6,m);
        }
    } pens[2];
    // work(pen,job) for every job, in one layer. Jobs leave the state of the renderer as they
    // found it. The first core takes them from the front, the second one from the back.
    template<class Work> void share(int jobs,Work &&work) {
        if(!team || jobs<2 || jobs>Team::max_jobs) {for(int i=0;i<jobs;++i)work(pens[0],i);return;}
        struct Run {
            Team &team;Pen &pen;Work &work;std::atomic<uint32_t> rest;int n=0;unsigned primitives[Team::max_jobs]{},shots[Team::max_jobs]{};
            int take(bool back) { // what is left: first in the lower half, end in the upper
                uint32_t v=rest.load();
                for(;;) {
                    const uint32_t first=v&0xffff,end=v>>16;if(first>=end)return -1;
                    if(rest.compare_exchange_weak(v,back?first|(end-1)<<16:(first+1)|end<<16))return int(back?end-1:first);
                }
            }
            static void second(void *p) {
                auto &r=*static_cast<Run *>(p);
                while(r.n<r.team.most) {
                    const int job=r.take(true);if(job<0)break;
                    r.work(r.pen,job);r.primitives[r.n]=unsigned(r.team.part.primitiveCount());
                    r.shots[r.n]=r.team.part_capture?r.team.part_capture->position():0;++r.n;
                }
            }
        } run{*team,pens[1],work,{uint32_t(jobs)<<16}};
        auto &g=*pens[0].g;g.forkPart(team->part);
        if(team->capture) {team->part_capture->begin(team->capture->skips());team->part.setTriangleTap(Capture::tap,team->part_capture);}
        team->start(team->context,Run::second,&run);
        for(int job;(job=run.take(false))>=0;)work(pens[0],job);
        team->wait(team->context);
        g.joinPart(team->part,run.primitives,run.n);
        if(team->capture)team->capture->add_part(*team->part_capture,run.shots,unsigned(run.n));
        team->helped+=uint32_t(run.n);team->jobs+=uint32_t(jobs);
    }
    // What the camera sees, as planes in world space. An object whose box lies wholly outside
    // one of them would only give triangles that the library drops: it is not even started.
    struct View {
        C eye,right,up,plane[5];
        View(C from,C at,float degrees,float near):eye(from) {
            const C ahead=demo::unit(at-from);right=demo::unit(demo::cross(ahead,{0,1,0}));up=demo::cross(right,ahead);
            const float ty=std::tan(degrees*pi/360),tx=ty*width/height;
            plane[0]=ahead;plane[1]=ahead*tx+right;plane[2]=ahead*tx-right;plane[3]=ahead*ty+up;plane[4]=ahead*ty-up;limit=near;
        }
        bool sees(C middle,C half) const {
            const C m=middle-eye;
            for(int i=0;i<5;++i) {
                const C &n=plane[i];const float reach=std::fabs(n.x)*half.x+std::fabs(n.y)*half.y+std::fabs(n.z)*half.z;
                if(demo::dot(n,m)+reach<(i?0:limit)-.03f)return false; // a margin for rounding and for wide points
            }
            return true;
        }
        float limit;
    };
    static void screen_space(g3::Graphics3D &g) {g.setOrthographicProjection(0,float(width),float(height),0,-1,1);}

    // ---- city
    static constexpr float pitch=3.4f,packed_unit=15.f/32767;
    static constexpr int block_quads=36,block_total=18*4+9*2,car_quads=16;
    enum Part {Wall,Warm,Cool,Neon,Neon2,parts};
    struct Block {
        int32_t key;uint16_t first[parts+1];
        g3::PackedVertex vertices[block_quads*4];
    };
    Block *blocks=nullptr;g3::PackedVertex *cars=nullptr;uint16_t car_first[4]{};
    struct Mesh { // quads with an outward normal; corners in any turn
        g3::PackedVertex *out;int count=0,limit;
        void quad(C a,C b,C c,C d,C n) {
            if(count>=limit)return;
            if(demo::dot(demo::cross(b-a,c-a),n)<0)std::swap(b,d);
            const C p[4]={a,b,c,d};
            for(int i=0;i<4;++i) {
                auto &o=out[count*4+i];o={};
                auto q=[](float v){return int16_t(std::lrint(v/packed_unit));};
                o.position[0]=q(p[i].x);o.position[1]=q(p[i].y);o.position[2]=q(p[i].z);
                o.normal[0]=int8_t(n.x*127);o.normal[1]=int8_t(n.y*127);o.normal[2]=int8_t(n.z*127);
                o.color[0]=o.color[1]=o.color[2]=255;
            }
            ++count;
        }
    };
    static constexpr C neon[5]={{1,.18f,.62f},{.12f,.90f,1},{1,.72f,.20f},{.62f,.32f,1},{.25f,1,.62f}};
    struct Shape {uint32_t id;float a,b,x0,w,depth,top;};
    static Shape shape(int row,int side,int column) {
        Shape s;s.id=uint32_t(row)*8u+unsigned(side>0)*4u+unsigned(column);s.a=unit_hash(s.id,1);s.b=unit_hash(s.id,2);
        s.x0=column?5.7f:2.75f;s.w=column?2.9f:2.2f+.5f*s.b;s.depth=pitch*(.68f+.2f*s.a);
        s.top=column?5.5f+7.5f*s.a:2.1f+4.6f*s.a*s.a+1.2f*s.b;return s;
    }
    // Nearest corner at the origin, away from the viewer is -z. A wall along the street is
    // at most 1.75 long: a triangle that crosses the near plane is dropped whole, and by
    // then a piece that short is already outside the picture.
    static void build_block(Block &o,const Shape &s,int side,int column,int floors,bool mirrored) {
        Mesh m{o.vertices,0,block_quads};
        const float xa=side>0?s.x0:-(s.x0+s.w),xb=xa+s.w,street=float(side)*s.x0,d=s.depth,half=d*.5f;
        const C front{0,0,1},road{float(-side),0,0};
        auto face=[&](float l,float r,float y0,float y1,float z){m.quad({l,y0,z},{r,y0,z},{r,y1,z},{l,y1,z},front);};
        auto along=[&](float x,float y0,float y1,float n,float f){m.quad({x,y0,-n},{x,y0,-f},{x,y1,-f},{x,y1,-n},road);};
        o.first[Wall]=0;
        face(xa,xb,0,s.top,0);along(street,0,s.top,0,half);along(street,0,s.top,half,d);
        if(!column && s.a>.35f) {
            const float l=xa+s.w*.2f,r=xb-s.w*.2f,h=s.top+.7f+s.b,x=side>0?l:r;
            face(l,r,s.top,h,-.35f);along(x,s.top,h,.35f,half);along(x,s.top,h,half,d-.35f);
        }
        const bool sign=!column && hash(s.id,5)%3==0;
        const float sy=.9f+.8f*s.b,sq=street-side*.42f,sl=std::min(street,sq),sr=std::max(street,sq);
        if(sign) {face(sl,sr,sy,sy+1.25f,-.55f);along(sq,sy,sy+1.25f,.55f,.63f);}
        for(int part=Warm;part<=Cool;++part) {
            o.first[part]=uint16_t(m.count);
            for(int f=0;f<floors;++f) {
                const float y=.75f+(s.top-1.f)*f/floors,h=std::min(.24f,(s.top-1.f)/floors*.42f);const uint32_t k=hash(s.id,20u+unsigned(f));
                if((k&3?Warm:Cool)!=part || (column && mirrored))continue;
                const float l=.12f+.25f*float((k>>4)&3)/3,r=.88f-.3f*float((k>>6)&3)/3;
                face(xa+s.w*l,xa+s.w*r,y,y+h,0);
                if(!column) {along(street,y,y+h,d*l,half);along(street,y,y+h,half,d*r);}
            }
        }
        o.first[Neon]=uint16_t(m.count);
        if(!column) {along(street,s.top-.06f,s.top,0,half);along(street,s.top-.06f,s.top,half,d);face(xa,xb,s.top-.06f,s.top,0);}
        for(int pass=0;pass<2;++pass) {
            if(pass)o.first[Neon2]=uint16_t(m.count);
            if(sign)for(int n=0;n<3;++n)if(int(hash(s.id,40u+unsigned(n))&1)!=pass)face(sl+.06f,sr-.06f,sy+.12f+n*.37f,sy+.36f+n*.37f,-.55f);
        }
        o.first[parts]=uint16_t(m.count);
    }
    void build_car() { // nose at -z, 1.15 long
        Mesh m{cars,0,car_quads};
        auto box=[&](C lo,C hi) {
            m.quad({lo.x,lo.y,hi.z},{hi.x,lo.y,hi.z},{hi.x,hi.y,hi.z},{lo.x,hi.y,hi.z},{0,0,1});
            m.quad({lo.x,hi.y,lo.z},{hi.x,hi.y,lo.z},{hi.x,hi.y,hi.z},{lo.x,hi.y,hi.z},{0,1,0});
            m.quad({lo.x,lo.y,lo.z},{lo.x,lo.y,hi.z},{lo.x,hi.y,hi.z},{lo.x,hi.y,lo.z},{-1,0,0});
            m.quad({hi.x,lo.y,lo.z},{hi.x,lo.y,hi.z},{hi.x,hi.y,hi.z},{hi.x,hi.y,lo.z},{1,0,0});
        };
        box({-.27f,.10f,-1.15f},{.27f,.33f,0});car_first[1]=uint16_t(m.count);
        box({-.21f,.33f,-.85f},{.21f,.52f,-.28f});car_first[2]=uint16_t(m.count);
        for(float x:{-.25f,.08f})m.quad({x,.20f,0},{x+.17f,.20f,0},{x+.17f,.28f,0},{x,.28f,0},{0,0,1});
        car_first[3]=uint16_t(m.count);
    }
    void put(g3::Graphics3D &g,const g3::VertexBuffer &vb,int first,int last,const g3::Material &m,bool mirrored) {
        if(first==last)return;
        g3::Primitive p{};p.type=g3::PrimitiveType::TRIANGLES;p.indexCount=uint16_t((last-first)*6);p.vertexBuffer=&vb;
        p.indices=(mirrored?turned:quads)+first*6;p.material=&m;g.putPrimitive(p);
    }
    static g3::VertexBuffer packed(const g3::PackedVertex *v,int count) {
        g3::VertexBuffer vb{};vb.vertexCount=uint16_t(count);vb.packed=v;vb.scale={packed_unit,packed_unit,packed_unit};return vb;
    }
    void city(g3::Graphics3D &g,int load,double frame) {
        auto &pen=pens[0];const double lap=std::fmod(frame,14400.);const float travel=float(lap*.085),t=float(std::fmod(frame,1e6)*.045);
        const C eye{.55f*std::sin(t*.21f),1.55f+.25f*std::sin(t*.17f),0},at{.25f*std::sin(t*.21f+.6f),2.15f,-8};
        const C forward=demo::unit(at-eye);const float focal=height*.5f/std::tan(62*pi/360);
        const float hz=height*.5f+focal*forward.y/std::max(.1f,std::sqrt(1-forward.y*forward.y));
        g.enableEnvironmentLight({1,1,1,1});
        // Sky and the striped sun, straight in pixels.
        g.beginLayer(g3::LayerFlags::NO_DEPTH);screen_space(g);
        static constexpr C sky[8]={{.035f,.02f,.12f},{.07f,.03f,.20f},{.14f,.04f,.29f},{.26f,.06f,.37f},{.44f,.09f,.42f},{.66f,.15f,.42f},{.88f,.28f,.38f},{1,.50f,.36f}};
        const float W=float(width);float y0=0;
        for(int i=0;i<8;++i) {const float y1=i==7?std::min(float(height),hz+40):hz*std::pow((i+1)/8.f,.8f);pen.patch(0,y0,W,y0,W,y1,0,y1,rgb(sky[i]));y0=y1;}
        const float sx=W*.5f,radius=height*.27f,sy=hz-radius*.42f;
        for(int i=0;i<14;++i) {
            const float a=-std::cos(pi*i/14),b=a+(-std::cos(pi*(i+1)/14)-a)*(i<6?1.f:1.f-.06f*(i-5));
            const float xa=std::sqrt(std::max(0.f,1-a*a))*radius,xb=std::sqrt(std::max(0.f,1-b*b))*radius;
            pen.patch(sx-xa,sy+a*radius,sx+xa,sy+a*radius,sx+xb,sy+b*radius,sx-xb,sy+b*radius,rgb(mix({1,.93f,.52f},{1,.22f,.50f},i/13.f)));
        }
        pen.flush(quads);
        g.setPerspectiveProjection(62*pi/180,W/height,.3f,150);
        g.loadIdentity();g.lookAt({eye.x,eye.y,eye.z},{at.x,at.y,at.z});const View view(eye,at,62,.3f);
        g.enableParallelLight({-.18f,-.35f,-1},{1,1,1,1}); // from behind the viewer, a little from the right
        const int rows=std::array<int,3>{9,12,15}[load],first=int(std::floor(travel/pitch)),car_total=std::array<int,3>{6,9,12}[load];
        const float span=pitch*rows,fog_start=span*.35f,fog_end=span*1.15f;const C fog{.60f,.16f,.42f},floor{.055f,.035f,.10f};
        struct Car {float x,z;int dir;C paint;};Car car[12];
        for(int n=0;n<car_total;++n) {
            auto &c=car[n];c.dir=n&1?-1:1;const float speed=c.dir>0?.07f:-.215f;
            c.z=std::fmod(n*7.3f+float(lap*speed),span);if(c.z<0)c.z+=span;
            c.z+=1.2f;c.x=-c.dir*(n%4<2?.72f:1.45f);c.paint=neon[n%5]*.55f;
        }
        // Road: a wedge that starts just under the picture, then the lines and lamps on it.
        g.beginLayer(g3::LayerFlags::NO_DEPTH);
        pen.ground(-3.4f,1,3.4f,1,120,90,-120,90,floor);
        for(float side:{-1.f,1.f})pen.ground(side*2.05f,1,side*2.12f,1,side*2.12f,60,side*2.05f,60,{.10f,.85f,1});
        for(int i=0;i<rows*2;++i) {const float z=(first+i*.5f)*pitch-travel;if(z>.8f)pen.ground(-.035f,z,.035f,z,.035f,z+.8f,-.035f,z+.8f,{1,.85f,.45f});}
        for(int n=0;n<car_total;++n) {
            const auto &c=car[n];const float l=c.dir>0?1.7f:1.1f;const C lamp=c.dir>0?C{.8f,.08f,.13f}:C{.8f,.78f,.66f};
            if(c.z-l>.4f)for(float e:{-1.f,1.f})pen.ground(c.x+e*.2f,c.z,c.x+e*.12f,c.z,c.x+e*.16f,c.z-l,c.x+e*.16f,c.z-l,lamp);
        }
        pen.flush(quads);
        // Fog and the dark floor in front of a mirrored object are worked into the
        // materials, one step per object, so that every face keeps a single colour.
        const C soft{.34f,.26f,.52f},key{.75f,.32f,.36f},one{1,1,1},none{0,0,0};
        const float decal=-1.2e-4f; // a little nearer than the wall they lie on
        for(int pass=0;pass<2;++pass) {
            const bool mirrored=pass==0;g.beginLayer();g.pushState();if(mirrored)g.scale(1,-1,1);
            const auto material=[&](float haze,C base,C light,C key,float glow) {
                const float f=haze*(1-.45f*glow),keep=(1-f)*(mirrored?.42f:1.f);C add=fog*(f*(mirrored?.42f:1.f));if(mirrored)add=add+floor*.58f;
                return plain(C{base.x*light.x,base.y*light.y,base.z*light.z}*keep+add,C{base.x*key.x,base.y*key.y,base.z*key.z}*keep);
            };
            const auto body=packed(cars,car_first[3]*4);
            const auto drive=[&](g3::Graphics3D &g,int n) {
                const auto &c=car[n];if(!view.sees({c.x,mirrored?-.31f:.31f,-c.z-.575f},{.27f,.21f,.575f}))return;
                const float haze=demo::unit_range((c.z-fog_start)/(fog_end-fog_start));
                g.pushState();g.translate(c.x,0,-c.z);
                put(g,body,0,car_first[1],material(haze,c.paint,soft,key,0),mirrored);
                put(g,body,car_first[1],car_first[2],material(haze,{.06f,.07f,.14f},soft,key,0),mirrored);
                g.setDepthBias(decal);put(g,body,car_first[2],car_first[3],material(haze,c.dir>0?C{1,.10f,.16f}:C{1,.97f,.82f},one,none,1),mirrored);g.setDepthBias(0);
                g.popState();
            };
            const auto block=[&](g3::Graphics3D &g,int row,int side,int column) {
                const auto s=shape(row,side,column);const float near=row*pitch+.2f-travel;
                if(near+s.depth<.2f)return;
                // The box with the roof house (up to 1.7 higher) and the sign (.42 into the street).
                const float top=(s.top+1.7f)*.5f,x=side*(s.x0+(s.w-.42f)*.5f);
                if(!view.sees({x,mirrored?-top:top,-near-s.depth*.5f},{(s.w+.42f)*.5f,top,s.depth*.5f}))return;
                const int floors=mirrored?2:near<pitch*3?6:near<pitch*6?4:2;
                auto &b=blocks[mirrored?18*4+row%9*2+(side>0):row%18*4+(side>0)*2+column];
                const int32_t id=row*16+floors*2+1;
                if(b.key!=id) {b.key=id;build_block(b,s,side,column,floors,mirrored);}
                const float haze=demo::unit_range((near+s.depth*.5f-fog_start)/(fog_end-fog_start));
                const auto vb=packed(b.vertices,b.first[parts]*4);
                g.pushState();g.translate(0,0,-near);
                put(g,vb,b.first[Wall],b.first[Warm],material(haze,mix({.13f,.12f,.27f},{.25f,.15f,.36f},s.b),soft,key,0),mirrored);
                g.setDepthBias(decal);
                put(g,vb,b.first[Warm],b.first[Cool],material(haze,mix({1,.74f,.38f},{1,.92f,.70f},s.b),one,none,1),mirrored);
                put(g,vb,b.first[Cool],b.first[Neon],material(haze,{.45f,.80f,1},one,none,1),mirrored);
                const auto tone=hash(s.id,3);
                put(g,vb,b.first[Neon],b.first[Neon2],material(haze,neon[tone%5],one,none,1),mirrored);
                put(g,vb,b.first[Neon2],b.first[parts],material(haze,neon[(tone+2)%5],one,none,1),mirrored);
                g.setDepthBias(0);g.popState();
            };
            const int deep=mirrored?rows/2:rows;
            share(car_total+deep*(mirrored?2:4),[&](Pen &o,int job) {
                if(job<car_total) {drive(*o.g,job);return;}
                job-=car_total;block(*o.g,first+job/2%deep,job&1?1:-1,job/2/deep);
            });
            g.popState();
        }
    }

    // ---- gallery
    g3::Texture tiles{},chrome{},marble{},glass{},glow{};
    uint16_t *texture(g3::Texture &t,int size,g2::PixelFormat format) {
        auto *p=make<uint16_t>(size*size);t={};t.format=format;t.width=int16_t(size);t.height=int16_t(size);t.stride=size*2;t.pixels=reinterpret_cast<uint8_t *>(p);return p;
    }
    static float noise(float x,float y,int wrap) { // smooth, repeating every `wrap` cells
        const int i=int(std::floor(x)),j=int(std::floor(y));const float u=demo::smooth(x-i),v=demo::smooth(y-j);
        auto at=[&](int a,int b){return unit_hash(uint32_t((a%wrap+wrap)%wrap),uint32_t((b%wrap+wrap)%wrap)+977u);};
        return (at(i,j)*(1-u)+at(i+1,j)*u)*(1-v)+(at(i,j+1)*(1-u)+at(i+1,j+1)*u)*v;
    }
    static C heaven(C d) { // the room as the mirrors see it
        if(d.y<0) {
            const float k=1/std::max(.02f,-d.y);const int check=int(std::floor(d.x*k*1.2f))+int(std::floor(d.z*k*1.2f));
            return mix(check&1?C{.10f,.10f,.16f}:C{.42f,.40f,.50f},{.55f,.42f,.52f},demo::unit_range((k-2)*.12f));
        }
        C c=mix({1,.70f,.46f},{.10f,.20f,.52f},std::pow(d.y,.55f));
        const float sun=demo::dot(d,demo::unit({.55f,.6f,.58f}));if(sun>.93f)c=mix(c,{1,1,.92f},demo::smooth((sun-.93f)/.05f));
        if(d.y>.35f && d.y<.5f && std::fabs(d.x)<.7f)c=mix(c,{1,1,1},.75f); // a strip light
        return c;
    }
    bool paint() {
        auto *a=texture(tiles,64,g2::PixelFormat::RGB565),*b=texture(marble,128,g2::PixelFormat::RGB565),*c=texture(chrome,128,g2::PixelFormat::RGB565);
        auto *d=texture(glass,64,g2::PixelFormat::ARGB4444),*e=texture(glow,32,g2::PixelFormat::ARGB4444);
        if(!a || !b || !c || !d || !e) {tiles.pixels=nullptr;return false;}
        for(int y=0;y<64;++y)for(int x=0;x<64;++x) {
            const int u=x&31,v=y&31;const bool seam=u<1 || v<1,dark=((x>>5)^(y>>5))&1;
            const float n=.6f*noise(x/8.f,y/8.f,8)+.4f*noise(x/3.2f,y/3.2f,20);
            a[y*64+x]=demo::pack565(seam?C{.10f,.09f,.12f}:(dark?C{.24f,.22f,.32f}:C{.74f,.70f,.72f})*(.82f+.3f*n));
            // Stained glass: coloured cells between opaque lead.
            const float r=std::hypot(x-31.5f,y-31.5f)/32,s=std::atan2(y-31.5f,x-31.5f)/(2*pi)*8;const int cell=int(std::floor(s+8+(r>.55f?.5f:0)))%8;
            const float line=std::min({std::fabs(r-.55f),std::fabs(r-.93f),std::fabs(r-.22f)})*32,ray=std::fabs(s+(r>.55f?.5f:0)-std::round(s+(r>.55f?.5f:0)))*r*25;
            const C hue=r<.22f?C{1,.9f,.4f}:neon[(cell*2+(r>.55f?1:0))%5];const bool lead=line<1.3f || (r>.22f && r<.93f && ray<1.1f),out=r>.93f;
            const C k=lead || out?C{.12f,.10f,.12f}:hue;const unsigned alpha=lead?15:out?0:8;
            d[y*64+x]=uint16_t(alpha<<12|unsigned(k.x*15+.5f)<<8|unsigned(k.y*15+.5f)<<4|unsigned(k.z*15+.5f));
        }
        for(int y=0;y<128;++y)for(int x=0;x<128;++x) {
            const float w=std::fabs(std::sin((x+y)*2*pi/128+4*noise(x/32.f,y/32.f,4)+2*noise(x/16.f,y/16.f,8)+1.2f*noise(x/8.f,y/8.f,16)));
            b[y*128+x]=demo::pack565(mix({.36f,.30f,.38f},{.98f,.94f,.90f},std::pow(w,.4f)));
            const auto v=g3::envMapDir((x+.5f)/128,(y+.5f)/128);c[y*128+x]=demo::pack565(heaven({v.x,v.y,v.z}));
        }
        for(int y=0;y<32;++y)for(int x=0;x<32;++x) {
            const float r=std::hypot(x-15.5f,y-15.5f)/16,k=demo::unit_range(1-r);e[y*32+x]=uint16_t(unsigned(k*k*15+.5f)<<12|0xfff);
        }
        return true;
    }
    void gallery(g3::Graphics3D &g,int load,double frame) {
        using namespace g3::MaterialFlags;
        auto &pen=pens[0];const float t=float(std::fmod(frame,1e6)/30);
        // Evening sky: smoothly shaded quads in pixels.
        const float turn=t*.22f,height_eye=2.0f+.7f*std::sin(t*.31f),away=5.4f+.6f*std::sin(t*.17f);
        const C eye{away*std::sin(turn),height_eye,away*std::cos(turn)},at{0,1.25f,0},forward=demo::unit(at-eye);
        const float focal=height*.5f/std::tan(52*pi/360),W=float(width);
        const float hz=height*.5f+focal*forward.y/std::max(.1f,std::sqrt(1-forward.y*forward.y));
        const C dusk{.62f,.40f,.50f};
        g.enableEnvironmentLight({1,1,1,1});g.enableFog({dusk.x,dusk.y,dusk.z,1},7,17);
        g.beginLayer(g3::LayerFlags::NO_DEPTH);screen_space(g);
        const C top{.05f,.07f,.24f},middle{.34f,.22f,.46f};
        const float edge[4]={0,hz*.55f,hz+4,float(height)};const C tone[4]={top,middle,dusk,dusk};
        for(int i=0;i<3;++i) {
            pen.corner(0,edge[i],0,rgb(tone[i]));pen.corner(W,edge[i],0,rgb(tone[i]*1.08f));pen.corner(W,edge[i+1],0,rgb(tone[i+1]*1.08f));pen.corner(0,edge[i+1],0,rgb(tone[i+1]));
        }
        pen.flush(quads);
        g.setPerspectiveProjection(52*pi/180,W/height,.3f,60);
        g.loadIdentity();g.lookAt({eye.x,eye.y,eye.z},{at.x,at.y,at.z});g.beginLayer();const View view(eye,at,52,.3f);
        g.enableParallelLight({-.55f,-.8f,-.45f},{1,1,1,1});
        const int around=std::array<int,3>{16,24,32}[load],stacks=around/2,balls=std::array<int,3>{4,6,9}[load];
        const float orbit=t*.6f,bob=t*1.7f;
        const auto ball_at=[&](int i) {const float a=i*2*pi/balls-orbit;return C{2.55f*std::cos(a),1.2f+.45f*std::sin(bob+i*1.9f),2.55f*std::sin(a)};};
        // Tiled ground: cells small enough that the near plane only drops ones out of view.
        const auto tiled=[&](Pen &o) {
            constexpr int n=14;constexpr float cell=2;uint16_t *index=o.scratch;int m=0;
            for(int j=0;j<=n;++j)for(int i=0;i<=n;++i) {const float x=(i-n/2)*cell,z=(j-n/2)*cell;o.corner(x,0,z,0xffffffffu,x*.5f,z*.5f);}
            for(int j=0;j<n;++j)for(int i=0;i<n;++i) {
                const float dx=(i+.5f-n/2)*cell,dz=(j+.5f-n/2)*cell;if(dx*dx+dz*dz>14.5f*14.5f)continue;
                const int a=j*(n+1)+i,b=a+n+1;for(int k:{a,b,b+1,a,b+1,a+1})index[m++]=uint16_t(k);
            }
            g3::Material mat=plain({.95f,.95f,.95f});mat.texture=&tiles;mat.flags=TEXTURE;o.put(index,m,mat);
        };
        // Soft shadows: a black disc through the alpha of the glow texture.
        const auto shadows=[&](Pen &o) {
            auto spot=[&](float x,float z,float r){o.corner(x-r,0,z-r,0,0,0);o.corner(x-r,0,z+r,0,0,1);o.corner(x+r,0,z+r,0,1,1);o.corner(x+r,0,z-r,0,1,0);};
            spot(.3f,.25f,2.0f);for(int i=0;i<balls;++i) {const C p=ball_at(i);spot(p.x+p.y*.5f,p.z+p.y*.4f,.62f);}
            for(int i=0;i<4;++i)spot(column_x(i)+.25f,column_z(i)+.2f,.95f);
            g3::Material mat=plain({0,0,0});mat.texture=&glow;mat.flags=TEXTURE|DOUBLE_SIDED;mat.blendMode=g2::BlendMode::ALPHA;mat.diffuse.a=.75f;
            o.g->setDepthBias(-2e-4f);o.put(quads,o.loose_count/4*6,mat);o.g->setDepthBias(0);
        };
        // Mirror finish: a turning ring around a ball. (setMaterial() keeps the address: never
        // a temporary, and nothing that ends before the shapes are put.)
        g3::Material mirror=plain({1,1,1});mirror.texture=&chrome;mirror.flags=TEXTURE|ENV_MAP;
        g3::Material gold=mirror;gold.ambient={1,.80f,.42f,1};
        const auto ring=[&](g3::Graphics3D &g) {
            g.setMaterial(mirror);g.pushState();g.translate(0,1.55f,0);g.rotate(t*.8f,0,1,0);g.rotate(1.15f+.25f*std::sin(t*.5f),1,0,0);
            g.putTorus({0,0,0},1.25f,.24f,around+around/2,stacks);g.popState();
        };
        // Marble columns, textured and smoothly shaded.
        g3::Material stone=plain({.42f,.40f,.50f},{.75f,.68f,.60f});stone.texture=&marble;stone.flags=TEXTURE;
        const g3::Material trim=plain({.30f,.24f,.34f},{.70f,.56f,.42f});
        const auto column=[&](g3::Graphics3D &g,int i) {
            const float x=column_x(i),z=column_z(i);if(!view.sees({x,1.55f,z},{.5f,1.55f,.5f}))return;
            g.setMaterial(stone);g.putCylinder({x,1.55f,z},.34f,2.7f,around,2,false);
            g.setMaterial(trim);g.putCube({x,.1f,z},{1,.2f,1});g.putCube({x,3.0f,z},{.95f,.2f,.95f});
        };
        // Smoothly shaded balls going round.
        const auto ball=[&](g3::Graphics3D &g,int i) {
            const C p=ball_at(i),c=neon[i%5];if(!view.sees(p,{.34f,.34f,.34f}))return;
            const g3::Material shell=plain(c*.38f,c*.85f);g.setMaterial(shell);g.putSphereUV({p.x,p.y,p.z},.34f,around*3/4,stacks*3/4);
        };
        // Lines and points, unlit.
        const g3::Material wire=plain({0,0,0},{1,.92f,.75f});
        const auto dust=[&](Pen &o) {
            auto &g=*o.g;g.setMaterial(wire);g.pushState();g.translate(0,1.55f,0);g.rotate(-t*.5f,.3f,1,.2f);g.putWireCube({0,0,0},{2.2f,2.2f,2.2f});g.popState();
            const int n=std::array<int,3>{60,100,160}[load];uint16_t *index=o.scratch;const float drift=t*.12f;
            for(int i=0;i<n;++i) {
                const float a=unit_hash(uint32_t(i),1)*2*pi+drift,r=1.5f+5*unit_hash(uint32_t(i),2),y=std::fmod(unit_hash(uint32_t(i),3)*4+t*(.12f+.2f*unit_hash(uint32_t(i),4)),4.f);
                o.corner(r*std::cos(a),y+.05f,r*std::sin(a),0xffffffffu);index[i]=uint16_t(i);
            }
            const g3::Material mat=plain({0,0,0},{1,.95f,.8f});
            g.setPointSize(2);o.put(index,n,mat,g3::PrimitiveType::POINTS);g.setPointSize(1);
        };
        // Stained glass windows between the columns, then lights that add up.
        const auto windows=[&](Pen &o) {
            g3::Material mat=plain({1,1,1});mat.texture=&glass;mat.flags=TEXTURE|DOUBLE_SIDED;mat.blendMode=g2::BlendMode::ALPHA;
            for(int i=0;i<4;++i) {
                const float a=pi*.5f*i,x=6.4f*std::cos(a),z=6.4f*std::sin(a),dx=-std::sin(a+.35f*std::sin(t+i))*1.15f,dz=std::cos(a+.35f*std::sin(t+i))*1.15f;
                o.corner(x-dx,.45f,z-dz,0,0,1);o.corner(x+dx,.45f,z+dz,0,1,1);o.corner(x+dx,2.75f,z+dz,0,1,0);o.corner(x-dx,2.75f,z-dz,0,0,0);
            }
            o.put(quads,o.loose_count/4*6,mat);
        };
        // Each product rounded by itself, whatever the compiler merges around it.
        const volatile C p1{view.right.y*forward.z,view.right.z*forward.x,view.right.x*forward.y},p2{view.right.z*forward.y,view.right.x*forward.z,view.right.y*forward.x};
        const C side=view.right,up{p1.x-p2.x,p1.y-p2.y,p1.z-p2.z};
        const auto lights=[&](Pen &o) {
            g3::Material shine=plain({1,1,1});shine.texture=&glow;shine.flags=TEXTURE|DOUBLE_SIDED|VERTEX_COLOR;shine.blendMode=g2::BlendMode::ADD;const float pulse=t*5;
            for(int i=0;i<balls;++i) {
                // ball_at() +-side*r +-up*r with the roundings written out: they do not depend
                // on what the compiler merges. (side.y is 0.)
                const float turn=i*2*pi/balls-orbit,wx=std::cos(turn),wz=std::sin(turn),y=__builtin_fmaf(std::sin(bob+i*1.9f),.45f,1.2f),r=__builtin_fmaf(std::sin(pulse+i),.12f,.75f);
                const auto at=[&](float s,float u){return C{__builtin_fmaf(up.x*u,r,__builtin_fmaf(wx,2.55f,side.x*r*s)),__builtin_fmaf(up.y*u,r,y),__builtin_fmaf(up.z*u,r,__builtin_fmaf(wz,2.55f,side.z*r*s))};};
                const auto k=rgb(neon[i%5]*.45f);const C a=at(-1,-1),b=at(1,-1),c=at(1,1),d=at(-1,1);
                o.corner(a.x,a.y,a.z,k,0,1);o.corner(b.x,b.y,b.z,k,1,1);o.corner(c.x,c.y,c.z,k,1,0);o.corner(d.x,d.y,d.z,k,0,0);
            }
            o.put(quads,o.loose_count/4*6,shine);
        };
        share(8+4+balls-1,[&](Pen &o,int job) {
            if(job==0)tiled(o);
            else if(job==1)shadows(o);
            else if(job==2)ring(*o.g);
            else if(job==3) {o.g->setMaterial(gold);o.g->putSphereUV({0,1.55f,0},.62f,around,stacks);}
            else if((job-=4)<4)column(*o.g,job);
            else if((job-=4)<balls)ball(*o.g,job);
            else if((job-=balls)==0)dust(o);
            else if(job==1)windows(o);
            else lights(o);
        });
    }
    static float column_x(int i) {return i&1?5.f:-5.f;}
    static float column_z(int i) {return i&2?5.f:-5.f;}
    void lab_list(g3::Graphics3D &g,SceneId id,int load,uint32_t frame) {
        Request r{id==SceneId::LabWind?Scene::Flow:Scene::Polygon,load,frame,id==SceneId::LabDancer?PolygonDemo::Dancer:id==SceneId::LabRobot?PolygonDemo::Robot:PolygonDemo::City};
        Work w{};demo::build(r,list,w);int n=0;
        for(const auto &t:list) {
            const unsigned c=t.color,R=c>>11,G=(c>>5)&63,B=c&31;const uint32_t color=0xff000000u|(R<<3|R>>2)<<16|(G<<2|G>>4)<<8|(B<<3|B>>2);
            for(const auto &p:t.v) {auto &o=corners[n++];o.position={float(int32_t(p.x))/16.f,float(int32_t(p.y))/16.f,float(int32_t(p.z))-65536.f};o.normal={0,0,1};o.color=color;}
        }
        g.disableParallelLight();g.enableEnvironmentLight({1,1,1,1});g.setOrthographicProjection(0,float(width),float(height),0,0,65536);
        g3::Material m=plain({1,1,1});m.flags=g3::MaterialFlags::VERTEX_COLOR|g3::MaterialFlags::DOUBLE_SIDED;
        g3::VertexBuffer vb{};vb.vertexCount=uint16_t(n);vb.vertices=corners;
        g3::Primitive p{};p.type=g3::PrimitiveType::TRIANGLES;p.indexCount=uint16_t(n);p.vertexBuffer=&vb;p.indices=counting;p.material=&m;g.putPrimitive(p);
    }
};
}
