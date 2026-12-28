#pragma once
// Air past a cylinder, solved step by step (D2Q9 lattice Boltzmann, BGK), never replayed:
// the vortices grow out of the equations. The picture shows the solved vorticity as smooth
// colour, with smoke lines carried by the solved velocity. Host physics only: the output is
// the usual ordered draw list, so CPU and FPGA draw the same thing.
#include "scene_2d.hpp"
#ifdef ESP_PLATFORM
#include "esp_timer.h"
#endif
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>
namespace lab::fluid {
constexpr int nx=64,ny=36,cells=(nx+2)*(ny+2);           // cells: with the border, the unit of Work::iterations
constexpr float pixels=float(width)/nx;                 // one cell on the screen
constexpr float inflow=.14f,omega=1/.5135f;              // lattice units
constexpr float centre_x=14.2f,centre_y=17.4f,radius=3.55f; // off the axis: the wake starts to swing by itself
constexpr int steps_per_frame=3,catch_up_frames=900;

// x*y+z. The flow is chaotic: one other rounding is another picture after some seconds. The
// board compiler joins a product and a sum into one rounding, and which product of a longer
// sum it joins would be its choice. Here the source says it. PC compilers join at most inside
// one expression: fused_apart is for the places where only the board joins.
#ifdef __riscv_flen
[[gnu::always_inline]] inline float fused(float x,float y,float z) {return __builtin_fmaf(x,y,z);}
[[gnu::always_inline]] inline float fused_apart(float x,float y,float z) {return __builtin_fmaf(x,y,z);}
#else
inline float fused(float x,float y,float z) {return x*y+z;}
inline float fused_apart(float x,float y,float z) {const float product=x*y;return z+product;}
#endif

class Tunnel {
    // One array, no second grid and no copied rows. Every value has exactly one reader in a
    // step, and that reader puts one of its results in the same place, already in the
    // direction it leaves. "Far" steps take their nine values from the neighbours, "near"
    // steps find them in the cell itself; the two kinds alternate. So a row may be advanced
    // as soon as the step before has passed the row after it, and several steps go over the
    // grid in one sweep, one row behind each other: the grid lives in PSRAM, and a sweep
    // reads and writes it once, whatever the number of steps.
    // 0 rest, 1 E, 2 N(+y), 3 W, 4 S, 5 NE, 6 NW, 7 SW, 8 SE
    struct Cell {float q[9];};
    std::vector<Cell> grid;
    // Values that enter over the right edge: copies of what left the last column one step
    // before. W stays in its row; NW and SW move a row per step, so their place turns.
    std::array<float,ny> edge_w,edge_nw,edge_sw;
    std::array<std::uint8_t,ny> wall_begin,wall_end;     // the cylinder in each row
    float in_e=0,in_ne=0,in_se=0;                        // values that enter over the left edge
    int turn=0;bool far=true;
    static void equilibrium(float rho,float a,float b,float *e) {
        const float s=1-1.5f*(a*a+b*b),r1=rho*(1/9.f),r2=rho*(1/36.f),p=a+b,m=a-b;
        e[0]=rho*(4/9.f)*s;
        e[1]=r1*(s+3*a+4.5f*a*a);e[3]=r1*(s-3*a+4.5f*a*a);
        e[2]=r1*(s+3*b+4.5f*b*b);e[4]=r1*(s-3*b+4.5f*b*b);
        e[5]=r2*(s+3*p+4.5f*p*p);e[7]=r2*(s-3*p+4.5f*p*p);
        e[8]=r2*(s+3*m+4.5f*m*m);e[6]=r2*(s-3*m+4.5f*m*m);
    }
    struct Out {float *u,*v,*density;};                  // any of the pairs may be left out
    struct Edge {float *w,*nw,*sw;};
    // One cell. Left/Right: it lies at that edge. Keep: store velocity (and density).
    template<bool Far,bool Left,bool Right,int Keep>
    [[gnu::always_inline]] inline void cell(Cell *below,Cell *same,Cell *above,int x,const Edge &edge,const Out &out) const {
        // Where value n comes from. The result of the opposite direction goes there.
        float &p0=same[0].q[0];
        float &p1=Far?same[-1].q[1]:same[0].q[3],&p3=Far?same[1].q[3]:same[0].q[1];
        float &p2=Far?below[0].q[2]:same[0].q[4],&p4=Far?above[0].q[4]:same[0].q[2];
        float &p5=Far?below[-1].q[5]:same[0].q[7],&p6=Far?below[1].q[6]:same[0].q[8];
        float &p7=Far?above[1].q[7]:same[0].q[5],&p8=Far?above[-1].q[8]:same[0].q[6];
        const float c0=p0,c2=p2,c4=p4;
        const float c1=Left?in_e:p1,c5=Left?in_ne:p5,c8=Left?in_se:p8;
        const float c3=Right?*edge.w:p3,c6=Right?*edge.nw:p6,c7=Right?*edge.sw:p7;
        const float rho=c0+c1+c2+c3+c4+c5+c6+c7+c8,over=1/rho;
        const float a=(c1+c5+c8-c3-c6-c7)*over,b=(c2+c5+c6-c4-c7-c8)*over;
        if(Keep>0) {out.u[x]=a;out.v[x]=b;}
        if(Keep>1)out.density[x]=rho;
        constexpr float keep=1-omega;
        const float s=fused(-1.5f,fused(a,a,b*b),1),r1=rho*(omega/9),r2=rho*(omega/36),p=a+b,m=a-b;
        const float sa=fused(4.5f*a,a,s),sb=fused(4.5f*b,b,s),sp=fused(4.5f*p,p,s),sm=fused(4.5f*m,m,s);
        p0=fused(keep,c0,rho*(omega*4/9)*s);
        const float o1=fused(keep,c1,r1*fused_apart(3,a,sa)),o3=fused(keep,c3,r1*fused_apart(-3,a,sa));
        const float o2=fused(keep,c2,r1*fused_apart(3,b,sb)),o4=fused(keep,c4,r1*fused_apart(-3,b,sb));
        const float o5=fused(keep,c5,r2*fused_apart(3,p,sp)),o7=fused(keep,c7,r2*fused_apart(-3,p,sp));
        const float o8=fused(keep,c8,r2*fused_apart(3,m,sm)),o6=fused(keep,c6,r2*fused_apart(-3,m,sm));
        p2=o4;p4=o2;
        if(!Far || !Left) {p1=o3;p5=o7;p8=o6;}
        if(!Far || !Right) {p3=o1;p6=o8;p7=o5;}
        if(Right) {*edge.w=o3;*edge.nw=o6;*edge.sw=o7;}
    }
    template<bool Far,int Keep> [[gnu::noinline]] void row(int y,const Out &out) {
        Cell *same=&grid[y*nx],*below=&grid[(y?y-1:ny-1)*nx],*above=&grid[(y<ny-1?y+1:0)*nx];
        const int back=y-turn,on=y+turn;
        const Edge edge{&edge_w[y],&edge_nw[back<0?back+ny:back],&edge_sw[on<ny?on:on-ny]};
        cell<Far,true,false,Keep>(below,same,above,0,edge,out);
        // Full-way bounce-back returns every value to where it came from: nothing to do
        // inside the cylinder, except that the air there stands still.
        const int first=wall_begin[y],last=wall_end[y];
        span<Far,Keep>(below,same,above,1,first,out);
        if(Keep)for(int x=first;x<last;++x)out.u[x]=out.v[x]=0;
        span<Far,Keep>(below,same,above,last,nx-1,out);
        cell<Far,false,true,Keep>(below+nx-1,same+nx-1,above+nx-1,nx-1,edge,out);
    }
    template<bool Far,int Keep> [[gnu::always_inline]] inline void span(Cell *below,Cell *same,Cell *above,int x,int end,Out out) const {
        below+=x;same+=x;above+=x;
        for(;x<end;++x,++below,++same,++above)cell<Far,false,false,Keep>(below,same,above,x,{},out);
    }
    template<int Keep> void row(bool from_far,int y,const Out &out) {
        if(from_far)row<true,Keep>(y,out);else row<false,Keep>(y,out);
    }
public:
    std::vector<float> u,v,density;                      // after the last step; pressure is density/3
    std::vector<float> mid_u,mid_v;                      // sweep(6): the velocity after three steps
    bool blocked(int x,int y) const {return x>=wall_begin[y] && x<wall_end[y];}
    static int at(int x,int y) {return y*nx+x;}
    void reset() {
        u.assign(nx*ny,inflow);v.assign(nx*ny,0);density.assign(nx*ny,1);mid_u.assign(nx*ny,0);mid_v.assign(nx*ny,0);
        for(int y=0;y<ny;++y) {
            wall_begin[y]=wall_end[y]=nx/2;
            for(int x=0;x<nx;++x)if((x-centre_x)*(x-centre_x)+(y-centre_y)*(y-centre_y)<radius*radius) {
                if(wall_begin[y]==nx/2)wall_begin[y]=std::uint8_t(x);
                wall_end[y]=std::uint8_t(x+1);
            }
        }
        grid.resize(nx*ny);
        for(int y=0;y<ny;++y)for(int x=0;x<nx;++x) {
            const float kick=.05f*std::exp(-((x-23.f)*(x-23.f)+(y-17.f)*(y-17.f))/18);
            equilibrium(1,inflow,kick,grid[at(x,y)].q);
        }
        Cell e;equilibrium(1,inflow,0,e.q);in_e=e.q[1];in_ne=e.q[5];in_se=e.q[8];
        for(int y=0;y<ny;++y) {
            const float *q=grid[at(nx-1,y)].q;
            edge_w[y]=q[3];edge_nw[(y+1)%ny]=q[6];edge_sw[(y+ny-1)%ny]=q[7];
        }
        turn=0;far=true;
    }
    // Up to six steps in one pass over the grid. Step k works one row behind step k-1 and
    // starts one row further on; the rows wrap, as the flow does.
    void sweep(int steps) {
        const int first_turn=turn;const bool first_far=far;
        for(int at_row=0;at_row<ny+2*(steps-1);++at_row)for(int k=std::max(0,(at_row-ny+2)/2);k<steps && 2*k<=at_row;++k) {
            const int y=(at_row-k)%ny;const std::size_t i=std::size_t(y*nx);
            turn=(first_turn+k)%ny;const bool from_far=first_far!=bool(k&1);
            if(k==steps-1)row<2>(from_far,y,{&u[i],&v[i],&density[i]});
            else if(k==2 && steps==6)row<1>(from_far,y,{&mid_u[i],&mid_v[i],nullptr});
            else row<0>(from_far,y,{});
        }
        turn=(first_turn+steps)%ny;far=first_far!=bool(steps&1);
    }
    void step() {sweep(1);}
};

class Smoke {
public:
    struct Point {float x,y;};
    static constexpr int lanes=22,length=110;
    std::array<std::array<Point,length>,lanes> trail;   // ring per lane, newest at head
    int head=0,used=0;
    void reset() {head=used=0;}
    static float lane_y(int n) {return fused(n-(lanes-1)*.5f,1.38f,centre_y);}
    static void velocity(const float *u,const float *v,float x,float y,float &a,float &b) {
        x=std::clamp(x,0.f,nx-1.01f);y=std::clamp(y,0.f,ny-1.01f);
        const int xi=int(x),yi=int(y),i=yi*nx+xi;const float s=x-xi,t=y-yi;
        const float w0=(1-s)*(1-t),w1=s*(1-t),w2=(1-s)*t,w3=s*t;
        u+=i;v+=i;
        a=fused(w3,u[nx+1],fused(w2,u[nx],fused(w0,u[0],w1*u[1])));
        b=fused(w3,v[nx+1],fused(w2,v[nx],fused(w0,v[0],w1*v[1])));
    }
    static void advance(Point &p,const float *u,const float *v) {
        constexpr float dt=steps_per_frame;
        if(p.x>nx)return;
        float a,b,c,d;velocity(u,v,p.x,p.y,a,b);velocity(u,v,fused(a*dt,.5f,p.x),fused(b*dt,.5f,p.y),c,d);
        p.x=fused(c,dt,p.x);p.y=fused(d,dt,p.y);
    }
    // The ticks of one sweep (one or two), each with its velocity; a new point per lane
    // follows every second tick. Each point is taken once, through all its ticks.
    struct Field {const float *u,*v;};
    void advance(const Field *field,int count,std::uint32_t &ticks) {
        const int emit_after=ticks%2?0:1;const bool emits=emit_after<count;ticks+=std::uint32_t(count);
        const int next=head+1==length?0:head+1;
        // A full ring gives the place of its oldest point to the new one.
        const int kept=used-(emits && used==length);
        for(int n=0;n<lanes;++n) {
            auto &lane=trail[n];
            for(int k=0,at=head;k<kept;++k) {
                auto p=lane[at];
                for(int f=0;f<count;++f)advance(p,field[f].u,field[f].v);
                lane[at]=p;at=at?at-1:length-1;
            }
            if(emits) {
                Point p{0,lane_y(n)};
                for(int f=emit_after+1;f<count;++f)advance(p,field[f].u,field[f].v);
                lane[next]=p;
            }
        }
        if(emits) {head=next;used=std::min(used+1,length);}
    }
};

class Scene {
    using Draw=scene2d::Draw;using Kind=scene2d::Kind;
    Tunnel tunnel;Smoke smoke;
    std::uint32_t frame=0,ticks=0;bool ready=false,tables=false;
    static std::uint32_t rgb(float r,float g,float b) {
        auto c=[](float v){return std::uint32_t(std::clamp(v,0.f,1.f)*255);};return c(r)<<16|c(g)<<8|c(b);
    }
    // The part of a colour that is left in RGB565.
    static std::uint32_t shown(std::uint32_t color) {return color&0xf8fcf8;}
    static constexpr int levels=48,still=levels/2;
    // Still air is the clear colour. One way of turning glows blue to white, the other
    // red to gold.
    static std::uint32_t shade(int level) {
        const float s=(level-still)/float(still),m=std::fabs(s),k=m*fused(-.9f,m,1.9f);
        const float r=5/255.f,g=10/255.f,b=23/255.f;
        if(level==still)return rgb(r,g,b);
        if(s<0)return rgb(fused(.95f*m*m,m,r),fused(.55f*m,m,fused(.42f,m,g)),fused(.95f,k,b));
        return rgb(fused(1.05f,k,r),fused(.72f*m*m,m,fused(.25f*m,m,g)),fused(.35f*m*m*m,m,fused(.22f*k,1-m,b)));
    }

    // ---- What never changes ----
    static constexpr int cell=2,tall=3,across=width/cell,bands=(height+tall-1)/tall;
    static constexpr int tile=32,tile_across=tile/cell,tiles=(across+tile_across-1)/tile_across,slices=tile/tall+2;
    static_assert(tile_across==16 && slices<=12);         // what the packed boxes have room for
    std::array<std::uint32_t,levels+2> palette;          // of a tone
    std::array<std::uint8_t,levels+1> tone;              // neighbouring levels of one RGB565 colour; 0 is the clear colour
    std::array<float,across> part;                       // a sample's place between two lattice columns ...
    std::array<std::uint16_t,nx> samples;                // ... the first of which begins the samples samples[x]..samples[x+1]
    std::array<float,Smoke::length> fade;
    std::array<std::array<float,3>,Smoke::lanes> lane_color;
    std::vector<Draw> ball;
    void build_tables() {
        // A tone is one unbroken stretch of levels: two levels of one tone have only that tone between them.
        const auto alike=[](int i,int k){return shown(shade(i))==shown(shade(k));};
        tone[0]=1;for(int i=1;i<=levels;++i)tone[i]=alike(i,i-1)?tone[i-1]:std::uint8_t(i+1);
        for(int i=still;i<=levels && alike(i,still);++i)tone[i]=0;
        for(int i=still-1;i>=0 && alike(i,still);--i)tone[i]=0;
        palette.fill(shade(still));
        for(int i=levels;i>=0;--i)if(tone[i])palette[tone[i]]=shade(i);
        constexpr float scale=cell/pixels;
        int column=0;samples[0]=0;
        for(int i=0;i<across;++i) {
            const float fx=std::clamp(fused(i+.5f,scale,-.5f),0.f,nx-1.001f);const int xi=int(fx);
            while(column<xi)samples[++column]=std::uint16_t(i);
            part[i]=fx-xi;
        }
        while(column<nx-1)samples[++column]=std::uint16_t(across);
        for(int k=0;k<Smoke::length;++k)fade[k]=1-.35f*k/float(Smoke::length);
        for(int n=0;n<Smoke::lanes;++n) {
            const float h=n/float(Smoke::lanes-1);
            const auto wave=[&](float shift){return fused(std::cos(6.2832f*(h-shift)),.5f,.5f);};
            lane_color[n]={fused(wave(.05f),.55f,.45f),fused(wave(.38f),.55f,.45f),fused(wave(.70f),.50f,.50f)};
        }
        build_ball();
        tables=true;
    }
    // The cylinder: a dark ball with a lit edge. The dark rows of one colour go out together,
    // over a little of the edge; the edge follows, left and right.
    void build_ball() {
        struct Row {int y,x0,x1,in0,in1;std::uint32_t edge,dark;};
        std::vector<Row> rows;ball.clear();
        const float ox=(centre_x+.5f)*pixels,oy=(centre_y+.5f)*pixels,r0=(radius-.15f)*pixels;
        for(int y=int(-r0);y<=int(r0);++y) {
            const float half=std::sqrt(std::max(0.f,r0*r0-float(y*y))),up=.5f-.5f*y/r0;
            const float inner=std::sqrt(std::max(0.f,(r0-2.5f)*(r0-2.5f)-float(y*y)));
            Row row{int(oy)+y,int(ox-half),int(ox+half),1,0,rgb(fused(up,.55f,.35f),fused(up,.52f,.42f),fused(up,.45f,.55f)),
                rgb(fused(up,.16f*up,.05f),fused(up,.18f*up,.06f),fused(up,.26f*up,.10f))};
            if(inner>0) {row.in0=int(ox-inner);row.in1=int(ox+inner);}
            rows.push_back(row);
        }
        for(std::size_t i=0,next;i<rows.size();i=next) {
            next=i+1;if(rows[i].in0>rows[i].in1)continue;
            int x0=rows[i].in0,x1=rows[i].in1,low=rows[i].x0,high=rows[i].x1;
            for(;next<rows.size() && rows[next].in0<=rows[next].in1 && shown(rows[next].dark)==shown(rows[i].dark);++next) {
                const auto &r=rows[next];const int a=std::min(x0,r.in0),b=std::max(x1,r.in1),l=std::max(low,r.x0),h=std::min(high,r.x1);
                if(a<l || b>h)break;
                x0=a;x1=b;low=l;high=h;
            }
            ball.push_back({Kind::Rect,x0,rows[i].y,x1,rows[next-1].y,rows[i].dark});
        }
        for(const auto &r:rows) {
            if(r.in0>r.in1) {ball.push_back({Kind::Rect,r.x0,r.y,r.x1,r.y,r.edge});continue;}
            if(r.x0<r.in0)ball.push_back({Kind::Rect,r.x0,r.y,r.in0-1,r.y,r.edge});
            if(r.in1<r.x1)ball.push_back({Kind::Rect,r.in1+1,r.y,r.x1,r.y,r.edge});
        }
    }

    // ---- The colour field ----
    struct Work_area {
        std::array<std::array<float,nx>,3> raw;          // rows of the shown quantity ...
        std::array<std::array<float,nx>,2> level;        // ... and of its colour level
        std::array<float,nx> line;
        // The strip being made: per sample column the boxes that begin there. A box is as high as
        // the bands with a run of its tone from that column on, and as wide as the widest of them.
        struct Column {
            // The last box: tone<<24 | band after its last<<20 | first band<<16 | limit of the
            // width-1<<12, and a bit for each band where a box begins.
            std::uint32_t state;
            std::uint16_t box[slices];                   // by first band: tone<<8 | band after the last<<4 | width-1
        };
        std::array<Column,across> columns;
    };
    std::vector<Work_area> work_area;
    // Load picks the quantity: 0 speed, 1 vorticity, 2 pressure. Each is scaled so that
    // the clear colour is the undisturbed stream.
    void quantity(int load,int y,float *q) const {
        const float *u=&tunnel.u[y*nx],*v=&tunnel.v[y*nx],*density=&tunnel.density[y*nx];
        if(load==1) {
            if(y<1 || y>=ny-1) {std::fill_n(q,nx,0.f);return;}
            q[0]=q[nx-1]=0;
            for(int x=1;x<nx-1;++x)q[x]=((v[x+1]-v[x-1])-(u[x+nx]-u[x-nx]))*12.f;
            return;
        }
        if(load==2)for(int x=0;x<nx;++x)q[x]=(density[x]-1)*60.f;
        else for(int x=0;x<nx;++x)q[x]=(std::sqrt(fused(u[x],u[x],v[x]*v[x]))-inflow)*22.f;
        for(int x=0;x<nx;++x)if(tunnel.blocked(x,y))q[x]=0; // hidden under the cylinder
    }
    // The lattice carries a cell-to-cell ripple next to the cylinder: 1-2-1 both ways. Then a
    // soft limit: detail stays visible in the strong cores. Faint ripples are cut.
    static void soften(const float *below,const float *p,const float *above,bool border,float *level) {
        for(int x=0;x<nx;++x) {
            float c=p[x];
            if(!border && x && x<nx-1)
                c=(fused(4,p[x],2*(p[x-1]+p[x+1]+below[x]+above[x]))+below[x-1]+below[x+1]+above[x-1]+above[x+1])*(1/16.f);
            const float m=std::fabs(c)-.12f;
            if(!(m>0)) {level[x]=still;continue;}
            const float q=still*(m/(1+m));
            level[x]=c<0?still-q:still+q;
        }
    }
    // Adds a run of one band to the boxes: samples a..b-1 of a tone, which may get as wide as
    // the clear air that follows permits. What a box covers too much begins further right and
    // is drawn later; only clear air is not drawn. Tiles are drawn on their own, so a run
    // begins again in each of them.
    [[gnu::always_inline]] static void add(Work_area &w,int slice,int a,int b,int tone_here,int clear) {
        const unsigned key=unsigned(tone_here<<4|slice),after=key+1,begin=1u<<slice|unsigned(slice)<<16;
        for(;;) {
            const int border=(b-1)&-tile_across,from=std::max(a,border);
            const unsigned wide=unsigned(b-1-border),limit=unsigned(std::min(clear-border,tile_across)-1);
            auto &column=w.columns[from];const unsigned state=column.state;
            std::uint16_t *box=column.box+slice;
            unsigned next=limit<<12|begin|(state&0xfff),width_here=wide;
            if(state>>20==key) {
                auto *const last=column.box+(state>>16&15);
                const unsigned widest=std::max(wide,*last&15u),narrowest=std::min(limit,state>>12&15);
                if(widest<=narrowest) {box=last;width_here=widest;next=(state&0xf0fff)|narrowest<<12;}
            }
            column.state=after<<20|next;*box=std::uint16_t(after<<4|width_here);
            if(from==a)return;
            b=border;
        }
    }
    // One band of samples as runs of one tone, from the right: so the end of a run and the
    // clear air behind it are known when its beginning is found.
    [[gnu::noinline]] void scan(Work_area &w,int slice) const {
        const float *line=w.line.data(),*place=part.data();
        const auto tone_of=[&](float level){return int(tone[int(level+.5f)]);};
        float right=line[nx-1];int tone_right=tone_of(right),now=-1,end=across,clear=2*across;
        const auto close=[&](int begin) {
            if(!now)clear=begin;else if(now>0)add(w,slice,begin,end,now,clear);
            end=begin;
        };
        for(int x=nx-2;x>=0;--x) {
            const float left=line[x];const int tone_left=tone_of(left);
            // Between two columns the level runs one way: equal tones at the ends are one run.
            if(tone_left!=now || tone_right!=now) {
                const float rise=right-left;
                for(int i=samples[x+1]-1,first=samples[x];i>=first;--i) {
                    const int found=tone_of(fused(rise,place[i],left));
                    if(found!=now) {close(i+1);now=found;if(found==tone_left)break;}
                }
            }
            right=left;tone_right=tone_left;
        }
        close(0);
    }
    // The boxes of one tile of the strip in drawing order, from left to right.
    template<typename Fn> static void hand_out(Work_area &w,int t,const std::uint8_t *top,Fn fn) {
        auto *column=&w.columns[t*tile_across];
        for(unsigned c=0;c<unsigned(tile_across);++c,++column) {
            unsigned begins=column->state&0xfff;
            if(!begins)continue;
            column->state=0;
            for(unsigned s=0;;) {
                while(!(begins&1)) {begins>>=1;++s;}
                const unsigned box=column->box[s],after=box>>4&15;
                fn(scene2d::Boxes::pack(c,top[s],box&15,top[after]-1u,box>>8));
                begins>>=after-s;s=after;
                if(!begins)break;
            }
        }
    }
    // The colour field as boxes, or without a place for them as draws.
    void field(int load,std::vector<Draw> &out,scene2d::Boxes *boxes) {
        if(work_area.empty()) {work_area.resize(1);out.reserve(4096);}
        if(boxes && boxes->list.empty()) {
            boxes->list.resize(12288); // from the start large enough to lie in PSRAM
            for(int i=0;i<=levels+1;++i) {const auto c=palette[i];boxes->ink[i]=std::uint16_t((c>>8&0xf800)|(c>>5&0x7e0)|(c>>3&31));}
        }
        std::size_t used=scene2d::Boxes::begin;
        auto &w=work_area[0];
        int have=-1,ready_row=-1; // last rows of raw and level
        const auto raw=[&](int y)->float * {return w.raw[(y+3)%3].data();};
        const auto level=[&](int y)->float * {return w.level[y&1].data();};
        const auto need=[&](int row) {
            for(;ready_row<row;) {
                ++ready_row;
                for(;have<std::min(ny-1,ready_row+1);) {++have;quantity(load,have,raw(have));}
                soften(raw(ready_row-1),raw(ready_row),raw(ready_row+1),ready_row==0 || ready_row==ny-1,level(ready_row));
            }
        };
        int band=0,slice=0;std::uint8_t top[slices+1];
        const int down=boxes?int(boxes->rows):tile;
        for(int strip=0;strip*down<height;++strip) {
            const int y0=strip*down,y1=std::min(height,y0+down);
            // The rest of a band across the strip border comes first. Its samples are still there.
            if(slice) {top[0]=0;scan(w,0);slice=1;}
            for(;band*tall<y1;++band) {
                const int py=band*tall;
                const float fy=std::clamp((py+tall*.5f)/pixels-.5f,0.f,ny-1.001f);const int yi=int(fy);const float t=fy-yi,s=1-t;
                need(yi+1);
                const float *a=level(yi),*b=level(yi+1);
                for(int x=0;x<nx;++x)w.line[x]=fused(a[x],s,b[x]*t);
                top[slice]=std::uint8_t(py-y0);scan(w,slice++);
            }
            top[slice]=std::uint8_t(y1-y0);
            if(boxes) {
                constexpr std::size_t most=std::size_t(across)*slices;
                if(boxes->list.size()<used+most)boxes->list.resize(used+most);
                auto *const list=boxes->list.data();auto *place=list+used;
                for(int t=0;t<tiles;++t) {
                    list[strip*tiles+t]=std::uint32_t(place-list);
                    hand_out(w,t,top,[&](std::uint32_t box) {*place++=box;});
                }
                used=std::size_t(place-list);list[(strip+1)*tiles]=std::uint32_t(used);
            } else for(int t=0;t<tiles;++t)hand_out(w,t,top,[&](std::uint32_t box) {
                using B=scene2d::Boxes;const int x=t*tile,y=strip*down;
                out.push_back({Kind::Rect,x+B::x0(box),y+B::y0(box),x+B::x1(box),y+B::y1(box),palette[B::tone(box)]});
            });
            if(band*tall==y1)slice=0;
        }
    }

    void lines(std::vector<Draw> &out,Work &w) const {
        struct Place {int x,y;};
        const auto place=[](const Smoke::Point &p){return Place{int((p.x+.5f)*pixels),int((p.y+.5f)*pixels)};};
        for(int n=0;n<Smoke::lanes;++n) {
            const auto &lane=smoke.trail[n];const auto &c=lane_color[n];
            if(smoke.used<2)continue;
            int at=smoke.head;Smoke::Point a=lane[at];Place from=place(a);
            // Level pieces of one colour that follow each other are one line.
            Draw held{};std::uint32_t held_color=~0u;
            const auto flush=[&] {if(held_color!=~0u)out.push_back(held);held_color=~0u;};
            for(int k=0;k+1<smoke.used;++k) {
                at=at?at-1:Smoke::length-1;
                const auto b=lane[at];const Place to=place(b),start=from;const auto newer=a;a=b;from=to;
                if(newer.x>nx && b.x>nx)continue;
                const float dx=newer.x-b.x,dy=newer.y-b.y,d=fused(dx,dx,dy*dy);if(d>11)continue;
                ++w.lines;
                if((start.x>=width && to.x>=width) || (start.y<0 && to.y<0) || (start.y>=height && to.y>=height))continue;
                const float bright=std::clamp(fused(-.11f,d,1.25f),.25f,1.f)*fade[k];
                // The factors are at most one: no colour needs a limit.
                const std::uint32_t color=std::uint32_t(bright*c[0]*255)<<16|std::uint32_t(bright*c[1]*255)<<8|std::uint32_t(bright*c[2]*255);
                if(shown(color)==held_color && held.y0==held.y1 && held.y1==start.y && to.y==start.y && held.x1==start.x &&
                    held.x0>=held.x1 && start.x>=to.x) {held.x1=to.x;continue;}
                flush();held={Kind::Line,start.x,start.y,to.x,to.y,color};held_color=shown(color);
            }
            flush();
        }
    }
public:
    bool prepare(const Request &r,std::vector<Draw> &out,Work &w,scene2d::Boxes *boxes=nullptr) {
        if(!tables)build_tables();
        // A frame continues the run of the frame before it. Going back, or jumping further
        // than the catch-up limit, starts the wind again.
        if(!ready || r.frame<frame || r.frame-frame>catch_up_frames) {
            tunnel.reset();smoke.reset();ready=true;ticks=0;frame=r.frame>catch_up_frames?r.frame:0;
        }
#ifdef ESP_PLATFORM
        const auto clock=[]{return esp_timer_get_time();};
#else
        const auto clock=[]{return std::int64_t(0);};
#endif
        const auto solve_begin=clock();
        while(frame<r.frame) {
            // Two frames in one sweep, as the live picture asks for them.
            const int count=r.frame-frame>1?2:1;
            tunnel.sweep(count*steps_per_frame);
            const Smoke::Field last{tunnel.u.data(),tunnel.v.data()},fields[2]={count>1?Smoke::Field{tunnel.mid_u.data(),tunnel.mid_v.data()}:last,last};
            smoke.advance(fields,count,ticks);
            frame+=std::uint32_t(count);w.iterations+=std::uint32_t(count)*cells*steps_per_frame;
        }
        host_times.solve=uint32_t(clock()-solve_begin);
        out.clear();
        field(r.load,out,boxes);
        lines(out,w);
        out.insert(out.end(),ball.begin(),ball.end());
        w.vertices=smoke.used*Smoke::lanes;
        return true;
    }
};
}
