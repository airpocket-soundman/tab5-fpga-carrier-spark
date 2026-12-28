#pragma once
// The picture of reference/cpp/integer_raster.hpp, pixel for pixel, for the CPU: the covered part
// of every row is worked out first, the depth goes along it by additions (quotient and remainder,
// so it is the reference's rounded-down division), and colour and depth are made in small bands
// that fit into internal memory. Bands do not depend on each other: two cores can share them.
#include "scene_geometry.hpp"
#include <algorithm>
#include <atomic>
#include <cstring>
#include <type_traits>
#include <vector>
namespace lab::fast_raster {
struct Triangle {std::int32_t x[3],y[3];std::uint16_t z[3],color;std::int16_t row0,row1;}; // rows it may touch
inline std::int64_t floor_div(std::int64_t n,std::int64_t d) {const auto q=n/d;return q-(n%d<0);} // d>0
class Picture {
    std::vector<Triangle> list;std::vector<std::uint32_t> first;std::vector<std::uint16_t> order;
    int rows=0;std::uint16_t clear=0;std::atomic<int> next{0};
    // N/area as quotient and remainder. The float quotient is off by very little.
    template<class U> static void split(std::int64_t n,U area,float inverse,std::int32_t &q,U &r) {
        const float estimate=float(n)*inverse;
        std::int64_t whole;
        if(std::is_same<U,std::uint32_t>::value && estimate>-1e6f && estimate<1e6f) {
            whole=std::int32_t(estimate);auto rest=n-whole*std::int64_t(area);
            while(rest<0) {rest+=area;--whole;}
            while(rest>=std::int64_t(area)) {rest-=area;++whole;}
            q=std::int32_t(whole);r=U(rest);return;
        }
        whole=floor_div(n,std::int64_t(area));q=std::int32_t(std::uint32_t(whole));r=U(n-whole*std::int64_t(area));
    }
    // I: wide enough for every edge value. U: the same, unsigned.
    template<class I,class U> static void draw(const Triangle &t,int top,int bottom,std::uint16_t *color,std::uint16_t *depth) {
        std::int32_t x[3]={t.x[0],t.x[1],t.x[2]},y[3]={t.y[0],t.y[1],t.y[2]};std::int64_t z[3]={t.z[0],t.z[1],t.z[2]};
        I signed_area=I(x[1]-x[0])*(y[2]-y[0])-I(y[1]-y[0])*(x[2]-x[0]);
        if(!signed_area)return;
        if(signed_area<0) {std::swap(x[1],x[2]);std::swap(y[1],y[2]);std::swap(z[1],z[2]);signed_area=-signed_area;}
        const U area=U(signed_area);
        const int from=std::max<int>(top,t.row0),to=std::min<int>(bottom,t.row1);
        // Edge k goes from corner k+1 to k+2 and weighs corner k. value = at + step*column.
        struct Edge {I at,step,down,least;} e[3];std::int64_t zx=0,zy=0;
        for(int k=0;k<3;++k) {
            const int a=(k+1)%3,b=(k+2)%3;const std::int32_t dx=x[b]-x[a],dy=y[b]-y[a];
            e[k].step=-I(dy)*16;e[k].down=I(dx)*16;
            e[k].at=I(dx)*(from*16+8-y[a])-I(dy)*(8-x[a]);
            e[k].least=dy<0 || (dy==0 && dx>0)?0:1;
            zx+=std::int64_t(e[k].step)*z[k];zy+=std::int64_t(e[k].down)*z[k];
        }
        const int left_limit=std::max<int>(0,std::min({x[0],x[1],x[2]})>>4),right_limit=std::min<int>(width,(std::max({x[0],x[1],x[2]})>>4)+1);
        const float inverse=1.f/float(area);
        bool started=false;int column=0,row_of=0;std::int32_t q=0,qx=0,qy=0;U r=0,rx=0,ry=0;
        for(int row=from;row<to;++row) {
            int left=left_limit,right=right_limit;
            for(auto &k:e) {
                const I need=k.least-k.at; // step*column >= need
                if(k.step>0) {if(need>left*k.step)left=int((need+k.step-1)/k.step);} // need>0 here, as left>=0
                else if(k.step<0) {
                    if(need>0)right=0;
                    else right=int(std::min<I>(right,(-need)/(-k.step)+1));
                } else if(need>0)right=0;
            }
            if(left<right) {
                if(started && row==row_of+1 && std::abs(int(left-column))<=6) {
                    std::int64_t rest=std::int64_t(r)+ry+std::int64_t(left-column)*std::int64_t(rx);
                    std::uint32_t quotient=std::uint32_t(q)+std::uint32_t(qy)+std::uint32_t(left-column)*std::uint32_t(qx);
                    while(rest<0) {rest+=std::int64_t(area);--quotient;}
                    while(rest>=std::int64_t(area)) {rest-=std::int64_t(area);++quotient;}
                    q=std::int32_t(quotient);r=U(rest);
                } else {
                    if(!started) {split<U>(zx,area,inverse,qx,rx);split<U>(zy,area,inverse,qy,ry);started=true;}
                    std::int64_t n=0;for(int k=0;k<3;++k)n+=(std::int64_t(e[k].at)+std::int64_t(e[k].step)*left)*z[k];
                    split<U>(n,area,inverse,q,r);
                }
                column=left;row_of=row;
                auto *c=color+std::size_t(row-top)*width+left,*d=depth+std::size_t(row-top)*width+left;auto *const end=c+(right-left);
                std::uint32_t value=std::uint32_t(q);U rest=r;const std::uint32_t across=std::uint32_t(qx);const U part=rx;const auto paint=t.color;
                do {
                    if(value>*d) {*d=std::uint16_t(value);*c=paint;}
                    value+=across;rest+=part;if(rest>=area) {rest-=area;++value;}
                    ++d;
                } while(++c!=end);
            }
            for(auto &k:e)k.at+=k.down;
        }
    }
public:
    // False: too many triangles for the list; nothing was changed.
    // wanted: only the triangles that touch these groups of 32 rows (bit = row/32) are kept.
    bool begin(const std::vector<GpuTriangle> &triangles,std::uint16_t clear_color,int band_rows,std::uint32_t wanted=~0u) {
        if(triangles.size()>65535 || band_rows<1)return false;
        rows=band_rows;clear=clear_color;next.store(0);const int bands=count();
        list.clear();list.reserve(triangles.size());first.assign(std::size_t(bands)+1,0);
        for(const auto &g:triangles) {
            Triangle t;for(int k=0;k<3;++k) {t.x[k]=std::int32_t(g.v[k].x);t.y[k]=std::int32_t(g.v[k].y);t.z[k]=std::uint16_t(g.v[k].z);}
            // Only rows and columns whose pixel centres lie inside the box.
            const auto low=std::min({t.y[0],t.y[1],t.y[2]}),high=std::max({t.y[0],t.y[1],t.y[2]});
            const auto near=std::min({t.x[0],t.x[1],t.x[2]}),far=std::max({t.x[0],t.x[1],t.x[2]});
            const int row0=std::max<int>(0,(low+7)>>4),row1=std::min<int>(height,((high-8)>>4)+1);
            if(row0>=row1 || std::max<int>(0,(near+7)>>4)>=std::min<int>(width,((far-8)>>4)+1))continue;
            if(!((wanted>>(row0/32))&((2u<<((row1-1)/32-row0/32))-1)))continue;
            t.row0=std::int16_t(row0);t.row1=std::int16_t(row1);t.color=g.color;
            for(int b=row0/rows;b<=(row1-1)/rows;++b)++first[std::size_t(b)+1];
            list.push_back(t);
        }
        for(int b=0;b<bands;++b)first[std::size_t(b)+1]+=first[std::size_t(b)];
        order.resize(first[std::size_t(bands)]);
        for(std::size_t i=0;i<list.size();++i)for(int b=list[i].row0/rows;b<=(list[i].row1-1)/rows;++b)order[first[std::size_t(b)]++]=std::uint16_t(i);
        for(int b=bands;b>0;--b)first[std::size_t(b)]=first[std::size_t(b)-1];
        first[0]=0;
        return true;
    }
    int count() const {return (height+rows-1)/rows;}
    std::size_t kept() const {return list.size();}
    static constexpr std::size_t scratch_bytes(int band_rows) {return std::size_t(band_rows)*width*4;}
    // Any number of tasks, each with its own scratch. Returns when no band is left to take.
    void work(std::uint16_t *scratch,std::uint16_t *out) {
        for(int b;(b=next.fetch_add(1))<count();)band(b,scratch,out);
    }
    void band(int b,std::uint16_t *scratch,std::uint16_t *out) {
        const std::size_t size=std::size_t(rows)*width;auto *color=scratch,*depth=scratch+size;
        {
            const int top=b*rows,bottom=std::min<int>(height,top+rows);
            std::fill_n(color,size,clear);std::memset(depth,0,size*2);
            for(auto i=first[std::size_t(b)];i<first[std::size_t(b)+1];++i) {
                const auto &t=list[order[i]];
                // Corners less than 32768 apart, and from the screen: 32 bits hold every edge value.
                const auto small=[](std::int32_t v) {return v>=-10000 && v<=22000;};
                if(small(t.x[0]) && small(t.x[1]) && small(t.x[2]) && small(t.y[0]) && small(t.y[1]) && small(t.y[2]))
                    draw<std::int32_t,std::uint32_t>(t,top,bottom,color,depth);
                else draw<std::int64_t,std::uint64_t>(t,top,bottom,color,depth);
            }
            std::memcpy(out+std::size_t(top)*width,color,std::size_t(bottom-top)*width*2);
        }
    }
};
}
