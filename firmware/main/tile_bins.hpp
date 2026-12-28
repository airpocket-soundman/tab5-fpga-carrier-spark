#pragma once
#include "scene_geometry.hpp"
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#endif
namespace lab {
class TileBins {
    struct Free {void operator()(void *p) const {std::free(p);}};
    template<class T> using Buffer=std::unique_ptr<T,Free>;
    struct Range {std::uint16_t x0,y0,x1,y1;};
    static_assert(sizeof(Range)==8,"range accounting");
    Buffer<std::uint32_t> offsets_;
    Buffer<std::uint16_t> indices_;
    unsigned columns_=0,tiles_=0,references_=0;
    std::size_t requested_peak_=0,retained_=0,heap_peak_=0;
    static std::int64_t floor_tile(std::int64_t value) {return value/512-(value%512<0);}
    // Per-triangle, per-pass stack plan only: no persistent/heap allocation.
    // Strict negative edge maxima reject a full tile's Q4 centers 8..504;
    // equality/top-left ambiguity and degenerate/out-of-range inputs stay.
    struct EdgePlan {bool refine=false;std::int64_t row[3]{},dx[3]{},dy[3]{};};
    static EdgePlan plan(const GpuTriangle &t,const Range &range) {
        EdgePlan p;
        for(const auto &v:t.v)if(v.x < -32768 || v.x>32767 || v.y < -32768 || v.y>32767)return p;
        auto edge=[](const auto &a,const auto &b,std::int64_t x,std::int64_t y){return (b.x-a.x)*(y-a.y)-(b.y-a.y)*(x-a.x);};
        const auto area=edge(t.v[0],t.v[1],t.v[2].x,t.v[2].y);
        if(!area)return p;
        p.refine=true;
        for(unsigned i=0;i<3;++i) {
            const auto &a=t.v[area>0?i:(i+1)%3],&b=t.v[area>0?(i+1)%3:i];
            const auto x=std::int64_t(range.x0)*512+(b.y<a.y?504:8);
            const auto y=std::int64_t(range.y0)*512+(b.x>a.x?504:8);
            p.row[i]=edge(a,b,x,y);
            p.dx[i]=-(b.y-a.y)*512;p.dy[i]=(b.x-a.x)*512;
        }
        return p;
    }
    template<class Accept>static void visit(const GpuTriangle &t,const Range &range,Accept accept) {
        if(range.x0>range.x1 || range.y0>range.y1)return;
        auto p=plan(t,range);
        for(unsigned y=range.y0;y<=range.y1;++y) {
            auto e0=p.row[0],e1=p.row[1],e2=p.row[2];
            for(unsigned x=range.x0;x<=range.x1;++x) {
                if(!p.refine || (e0>=0 && e1>=0 && e2>=0))accept(x,y);
                e0+=p.dx[0];e1+=p.dx[1];e2+=p.dx[2];
            }
            for(unsigned i=0;i<3;++i)p.row[i]+=p.dy[i];
        }
    }
    static std::size_t allocated(void *p,std::size_t requested) {
#ifdef ESP_PLATFORM
        (void)requested;
        return p?heap_caps_get_allocated_size(p):0;
#else
        return p?requested:0;
#endif
    }
public:
    using Allocate=void *(*)(std::size_t);
    bool build(const std::vector<GpuTriangle> &triangles,unsigned width,unsigned height,Allocate alloc=std::malloc) {
        offsets_.reset();indices_.reset();columns_=tiles_=references_=0;requested_peak_=retained_=heap_peak_=0;
        if(!width||!height||width>640||height>360||triangles.size()>1728||triangles.size()>=65536||!alloc)return false;
        const unsigned columns=(width+31)/32,rows=(height+31)/32,tiles=columns*rows;
        const std::size_t range_bytes=triangles.size()*sizeof(Range),offset_bytes=(tiles+1)*4,cursor_bytes=tiles*4;
        Buffer<Range> ranges(range_bytes?static_cast<Range*>(alloc(range_bytes)):nullptr);
        Buffer<std::uint32_t> offsets(static_cast<std::uint32_t*>(alloc(offset_bytes)));
        Buffer<std::uint32_t> cursors(static_cast<std::uint32_t*>(alloc(cursor_bytes)));
        if((range_bytes&&!ranges)||!offsets||!cursors)return false;
        std::memset(cursors.get(),0,cursor_bytes);
        for(unsigned n=0;n<triangles.size();++n) {
            const auto &v=triangles[n].v;
            auto x0=floor_tile(std::min({v[0].x,v[1].x,v[2].x})),x1=floor_tile(std::max({v[0].x,v[1].x,v[2].x}));
            auto y0=floor_tile(std::min({v[0].y,v[1].y,v[2].y})),y1=floor_tile(std::max({v[0].y,v[1].y,v[2].y}));
            auto &range=ranges.get()[n];range={1,1,0,0};
            if(x1<0||y1<0||x0>=columns||y0>=rows)continue;
            x0=std::max<std::int64_t>(0,x0);y0=std::max<std::int64_t>(0,y0);
            x1=std::min<std::int64_t>(columns-1,x1);y1=std::min<std::int64_t>(rows-1,y1);
            range={std::uint16_t(x0),std::uint16_t(y0),std::uint16_t(x1),std::uint16_t(y1)};
            visit(triangles[n],range,[&](unsigned x,unsigned y){++cursors.get()[y*columns+x];});
        }
        offsets.get()[0]=0;
        for(unsigned t=0;t<tiles;++t)offsets.get()[t+1]=offsets.get()[t]+cursors.get()[t];
        const unsigned references=offsets.get()[tiles];
        if(references>triangles.size()*tiles||references>1728u*240u)return false;
        const std::size_t index_bytes=references*2;
        Buffer<std::uint16_t> indices(index_bytes?static_cast<std::uint16_t*>(alloc(index_bytes)):nullptr);
        if(index_bytes&&!indices)return false;
        for(unsigned t=0;t<tiles;++t)cursors.get()[t]=offsets.get()[t];
        // Outer triangle order is original input order, so each bucket keeps
        // exact Z tie semantics. No sorting or vertex clipping; both passes use
        // the same conservative predicate.
        for(unsigned n=0;n<triangles.size();++n) {
            const auto &r=ranges.get()[n];
            visit(triangles[n],r,[&](unsigned x,unsigned y){indices.get()[cursors.get()[y*columns+x]++]=std::uint16_t(n);});
        }
        requested_peak_=range_bytes+offset_bytes+cursor_bytes+index_bytes;
        retained_=offset_bytes+index_bytes;
        heap_peak_=allocated(ranges.get(),range_bytes)+allocated(offsets.get(),offset_bytes)+allocated(cursors.get(),cursor_bytes)+allocated(indices.get(),index_bytes);
        columns_=columns;tiles_=tiles;references_=references;offsets_=std::move(offsets);indices_=std::move(indices);
        return true;
    }
    unsigned tile(unsigned x,unsigned y) const{return (y/32)*columns_+x/32;}
    unsigned begin(unsigned t) const{return offsets_.get()[t];}
    unsigned end(unsigned t) const{return offsets_.get()[t+1];}
    unsigned index(unsigned p) const{return indices_.get()[p];}
    unsigned tiles()const{return tiles_;}unsigned references()const{return references_;}
    std::size_t requested_peak_bytes()const{return requested_peak_;}
    std::size_t retained_bytes()const{return retained_;}
    std::size_t heap_peak_bytes()const{return heap_peak_;}
};
} // namespace lab
