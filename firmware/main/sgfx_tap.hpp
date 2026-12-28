#pragma once
// ShapoGFX triangles for the FPGA. The library's tap (patches/shapogfx-tap-simd.patch) hands
// over every primitive that passed culling; this keeps the flat opaque ones in the strip
// list format and marks the strips that hold anything else, which stay with the CPU.
// Portable: the PC test runs the same code.
#include "strip_list.hpp"
#include "shapoco/gfx3d/gfx3d.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
namespace lab::sgfx {
class Capture {
public:
    static constexpr unsigned max_shots=4000,max_refs=24000,max_layers=8,strips=strip::most_strips;
    static constexpr unsigned all_strips=(1u<<strips)-1;
    // Corners as x|y<<16 in Q12.4. Until finish() the depth is three floats, then the words
    // z0|z1<<16 and z2|color<<16 of the list. columns: the first two words of the list when
    // the triangle lies in one strip, else only the bits of a translucent one (word 2 [15:10]).
    struct Shot {
        uint32_t corner[3];union {float z[3];uint32_t depth[3];};
        uint32_t columns;uint16_t color;uint16_t first:5,last:5,layer:3,deep:1,whole:1,glass:1;
    };
    static_assert(sizeof(Shot)==32 && strips<=32);
    struct Reference {uint32_t columns;uint16_t shot;};
    // The arrays come from the caller (external memory on the device).
    static constexpr std::size_t shot_bytes=sizeof(Shot)*max_shots;
    static constexpr std::size_t bytes() {return shot_bytes+sizeof(Reference)*max_refs;}
    void attach(void *memory) {shots=static_cast<Shot *>(memory);order=reinterpret_cast<Reference *>(shots+max_shots);}
    void attach_part(void *memory) {shots=static_cast<Shot *>(memory);order=nullptr;} // shot_bytes, for add_part()
    // skip: flat triangles are kept out of the library's own scene, so its records are not
    // even computed. Only right when the whole picture goes to the FPGA.
    void begin(bool skip) {
        count=0;other=0;panes=0;overflow=false;skipping=skip;clipped=0;shift=strip::shift_now();
        for(auto &l:layers)l=Layer{};
        for(auto &c:keyed)c=Columns{};
    }
    // Translucent triangles of one colour go into the list too. Only when the circuit draws them
    // (dock_gpu::strip_blend()). It knows 16 weights, the library 64.
    bool glass=false;
    // Other opaque triangles (texture, smooth colour) go into the list in this colour, 0: they do not.
    // Where it comes back they are what one sees: the CPU draws them alone, into columns() of each
    // strip, and puts its pixels there. The colour should resemble theirs, for the odd pixel of an
    // edge where the two disagree.
    uint16_t key=0;
    struct Columns {int16_t from=0,to=0;}; // to: one past the last
    Columns columns(unsigned strip) const {return keyed[strip];}
    unsigned keyed_strips() const {unsigned m=0;for(unsigned k=0;k<strips;++k)if(keyed[k].to>keyed[k].from)m|=1u<<k;return m;}
    static bool tap(void *user,const shapoco::gfx3d::ScreenTri &t) {return static_cast<Capture *>(user)->take(t);}
    // Takes over what a second processor caught: its triangles in the order of the runs that
    // end at ends[n-1], ..., ends[0] (each run starts where the one before it in `ends` ends).
    void add_part(const Capture &part,const unsigned *ends,unsigned n) {
        for(unsigned i=n;i--;) {
            const unsigned from=i?ends[i-1]:0,size=ends[i]-from;
            if(count+size>max_shots) {overflow=true;break;}
            std::memcpy(static_cast<void *>(shots+count),part.shots+from,size*sizeof(Shot));count+=size;
        }
        other|=part.other;panes+=part.panes;overflow|=part.overflow;clipped+=part.clipped;
        for(unsigned k=0;k<strips;++k)if(part.keyed[k].to>part.keyed[k].from)widen(k,part.keyed[k].from,part.keyed[k].to);
        for(unsigned i=0;i<max_layers;++i) {
            const auto &p=part.layers[i];if(!p.count)continue;
            auto &l=layers[i];l.count+=p.count;l.deep=p.deep;l.near=std::min(l.near,p.near);l.far=std::max(l.far,p.far);
        }
    }
    unsigned position() const {return count;}
    bool skips() const {return skipping;}
    unsigned row_shift() const {return shift;} // the strips that the triangles were sorted into
    // Depth numbers and the triangles of each strip; after endScene().
    void finish() {
        // Every layer gets its own part of the 16-bit range, later layers nearer. A layer
        // without depth only needs one step per triangle.
        uint32_t steps=0,deep=0;
        for(const auto &l:layers)if(l.count) {if(l.deep)++deep;else steps+=l.count;}
        const uint32_t part=deep?(65535u-std::min<uint32_t>(steps,60000))/deep:0;uint32_t base=1;
        float scale[max_layers]{};uint32_t start[max_layers]{};
        for(unsigned i=0;i<max_layers;++i) {
            const auto &l=layers[i];if(!l.count)continue;
            start[i]=base;
            if(l.deep) {scale[i]=l.far>l.near?float(part-2)/(l.far-l.near):0;base+=part;} else base+=l.count;
        }
        unsigned at[strips+1]{};
        for(unsigned i=0;i<count;++i) {
            auto &s=shots[i];uint32_t z[3];
            if(s.deep) {const float far=layers[s.layer].far,k=scale[s.layer];for(int n=0;n<3;++n)z[n]=uint16_t(start[s.layer]+uint32_t((far-s.z[n])*k));}
            else z[0]=z[1]=z[2]=std::min<uint32_t>(65535,start[s.layer]++);
            s.depth[0]=z[0]|z[1]<<16;s.depth[1]=z[2]|uint32_t(s.color)<<16;
            if(s.whole)++at[s.first+1];else for(unsigned k=s.first,last=s.last;k<=last;++k)++at[k+1];
        }
        for(unsigned k=0;k<strips;++k)at[k+1]+=at[k];
        if(at[strips]>max_refs) {overflow=true;std::fill(from,from+strips,0u);std::fill(to_,to_+strips,0u);return;}
        for(unsigned k=0;k<strips;++k)from[k]=to_[k]=at[k];
        // The translucent ones after all others, as the library draws them; the depth test keeps
        // them behind what is nearer.
        for(unsigned round=0;round<(panes?2u:1u);++round)for(unsigned i=0;i<count;++i) {
            const auto &s=shots[i];if(s.glass!=round)continue;
            if(s.whole) {order[to_[s.first]++]={s.columns,uint16_t(i)};continue;}
            split(s,i);
        }
    }
    unsigned triangles() const {return count;}
    unsigned clipped_triangles() const {return clipped;}
    unsigned references(unsigned strip) const {return to_[strip]-from[strip];}
    unsigned references() const {unsigned n=0;for(unsigned k=0;k<strips;++k)n+=references(k);return n;}
    bool overflowed() const {return overflow;}
    // One bit per strip that the FPGA cannot draw completely.
    unsigned unsupported() const {return overflow?all_strips:other;}
    template<class Sink> bool encode(strip::Writer<Sink> &writer,unsigned strip,uint16_t color,uint16_t *pixels) const {
        if(!writer.clear(strip,color))return false;
        for(unsigned i=from[strip];i<to_[strip];++i) {const auto &r=order[i];const auto &s=shots[r.shot];if(!writer.packed(r.columns,s.corner,s.depth,strip))return false;}
        return writer.finish(strip,pixels);
    }
private:
    struct Layer {float near=1e9f,far=-1e9f;unsigned count=0;bool deep=false;};
    struct Point {float x,y,z;};
    Shot *shots=nullptr;Reference *order=nullptr;
    Columns keyed[strips];
    void widen(unsigned k,int lo,int hi) {
        auto &c=keyed[k];if(c.to<=c.from) {c.from=int16_t(lo);c.to=int16_t(hi);return;}
        c.from=std::min(c.from,int16_t(lo));c.to=std::max(c.to,int16_t(hi));
    }
    Layer layers[max_layers];uint32_t blend=0; // of the triangle in hand
    unsigned count=0,other=0,panes=0,clipped=0,shift=5,from[strips]{},to_[strips]{};bool overflow=false,skipping=false;
    static int32_t q4(float v) { // to the nearest 1/16, halves up
#ifdef __riscv_flen
        int32_t i;asm("fcvt.w.s %0,%1,rdn":"=r"(i):"f"(v*16+.5f));return i;
#else
        v=v*16+.5f;const int32_t i=int32_t(v);return i-(float(i)>v);
#endif
    }
    static uint32_t header(int32_t lo,int32_t hi) { // as strip::span(): the pixel columns with a margin
        const int32_t first=(lo-1)>>4,last=(hi+1)>>4;
        return 0x2000u|uint32_t(std::max<int32_t>(0,first))|uint32_t(std::min<int32_t>(width-1,last))<<16;
    }
    // The columns of a triangle in each of its strips. What an edge crosses at the line between
    // two strips counts for both, so it is computed once; as strip::span(), without its divisions.
    void split(const Shot &s,unsigned index) {
        struct Range {int32_t lo,hi;void add(int32_t a,int32_t b) {lo=std::min(lo,a);hi=std::max(hi,b);}};
        // lines[k]: along the upper edge of strip k; inside[k]: the corners between two lines.
        Range lines[strips+1],inside[strips];const int first=s.first,last=s.last,fine=int(shift)+4,deep=1<<fine; // in 1/16 rows
        for(int k=first;k<=last;++k)lines[k]=inside[k]={INT32_MAX,INT32_MIN};
        lines[last+1]={INT32_MAX,INT32_MIN};
        int32_t ax=int16_t(s.corner[0]),ay=int32_t(s.corner[0])>>16;
        for(int i=0;i<3;++i) {
            const uint32_t next=s.corner[i==2?0:i+1];const int32_t bx=int16_t(next),by=int32_t(next)>>16;
            const int own=ay>>fine;
            if(ay&(deep-1)) {if(own>=first && own<=last)inside[own].add(ax,ax);}
            else if(own>=first && own<=last+1)lines[own].add(ax,ax);
            // Lines with one end above and the other on or below them.
            const int from=std::max(first,int(std::min(ay,by)>>fine)+1),to=std::min(last+1,int(std::max(ay,by)>>fine));
            if(from<=to) { // wrong by less than 1/50 of the 1/16 pixel that is added on both sides
                const float slope=float(int(bx-ax))/float(int(by-ay));float down=float(from*deep-int(ay));
                for(int k=from;k<=to;++k,down+=float(deep)) {const int32_t x=ax+int32_t(slope*down);lines[k].add(x-1,x+1);}
            }
            ax=bx;ay=by;
        }
        for(int k=first;k<=last;++k) {
            const int32_t lo=std::min(inside[k].lo,std::min(lines[k].lo,lines[k+1].lo)),hi=std::max(inside[k].hi,std::max(lines[k].hi,lines[k+1].hi));
            if(lo<=hi && ((hi+1)>>4)>=0 && ((lo-1)>>4)<width)order[to_[k]++]={header(lo,hi)|s.columns,uint16_t(index)};
        }
    }
    // Opacity (1..64) of a translucent triangle of one colour, 0 for anything else. Only the
    // library of experiments/upstream-demos tells.
    template<class T> static auto opacity(const T &t,int)->decltype(unsigned(t.glass)) {return t.glass;}
    template<class T> static unsigned opacity(const T &,long) {return 0;}
    template<class T> static auto solid(const T &t,int)->decltype(bool(t.solid)) {return t.solid;}
    template<class T> static bool solid(const T &,long) {return false;}
    bool take(const shapoco::gfx3d::ScreenTri &t) {
        if(!t.simple && key && t.layer<max_layers && solid(t,0)) {
            const float lo=t.top-1,hi=t.bottom+1;
            if(hi<0 || lo>=height || t.right<0 || t.left>=width)return false;
            const int first=std::max(0,int(std::max(0.f,lo))>>shift),last=std::min(int(strip::count_of(shift))-1,int(std::min(float(height),hi))>>shift);
            const int from=int(std::max(0.f,t.left-1)),to=int(std::min(float(width),t.right+2));
            for(int k=first;k<=last;++k)widen(unsigned(k),from,to);
            blend=0;
            if(t.left>=-2000 && t.right<=2000 && t.top>=-1600 && t.bottom<=2000)add(t,key);else clip(t,key);
            return false; // the library draws it, too
        }
        const unsigned pane=t.simple || !glass?0:opacity(t,0);
        if((!t.simple && !pane) || t.layer>=max_layers) {
            // A line or a point may reach one pixel past its ends.
            const float lo=t.top-1,hi=t.bottom+1;
            if(hi<0 || lo>=height)return false;
            const int first=std::max(0,int(std::max(0.f,lo))>>shift),last=std::min(int(strip::count_of(shift))-1,int(std::min(float(height),hi))>>shift);
            for(int k=first;k<=last;++k)other|=1u<<k;
            return false;
        }
        blend=0;if(pane) {const unsigned weight=(pane+2)/4;if(!weight)return skipping;blend=(16u|(weight-1))<<26;} // strip::alpha_blend()
        const uint16_t color=uint16_t((t.r>>3)<<11|(t.g>>2)<<5|t.b>>3);
        if(t.left>=-2000 && t.right<=2000 && t.top>=-1600 && t.bottom<=2000) {
            add(t,color);return skipping;
        }
        clip(t,color);return skipping;
    }
    // Outside the numbers of a list: cut in the picture plane, where depth is linear.
    __attribute__((noinline)) void clip(const shapoco::gfx3d::ScreenTri &t,uint16_t color) {
        Point poly[8],next[8];int n=3;for(int i=0;i<3;++i)poly[i]={t.x[i],t.y[i],t.z[i]};
        for(int side=0;side<4;++side) {
            auto in=[&](const Point &p) {return side==0?p.x+1500:side==1?1500-p.x:side==2?p.y+1500:1500-p.y;};
            int m=0;
            for(int i=0;i<n;++i) {
                const Point &p=poly[i],&q=poly[i+1==n?0:i+1];const float a=in(p),b=in(q);
                if(a>=0)next[m++]=p;
                if((a>=0)!=(b>=0)) {
                    // From the same end for both triangles of an edge, so they get the same point.
                    const bool turn=p.x>q.x || (p.x==q.x && p.y>q.y);const Point &u=turn?q:p,&v=turn?p:q;
                    const float c=in(u),d=in(v),f=c/(c-d);
                    next[m++]={u.x+(v.x-u.x)*f,u.y+(v.y-u.y)*f,u.z+(v.z-u.z)*f};
                }
            }
            n=m;if(n<3)return;
            std::copy(next,next+n,poly);
        }
        ++clipped;
        auto piece=t;
        for(int i=1;i+1<n;++i) {
            const Point *const p[3]={&poly[0],&poly[i],&poly[i+1]};for(int k=0;k<3;++k) {piece.x[k]=p[k]->x;piece.y[k]=p[k]->y;piece.z[k]=p[k]->z;}
            piece.left=std::min({piece.x[0],piece.x[1],piece.x[2]});piece.right=std::max({piece.x[0],piece.x[1],piece.x[2]});
            piece.top=std::min({piece.y[0],piece.y[1],piece.y[2]});piece.bottom=std::max({piece.y[0],piece.y[1],piece.y[2]});
            add(piece,color);
        }
    }
    void add(const shapoco::gfx3d::ScreenTri &t,uint16_t color) {
        if(count==max_shots) {overflow=true;return;}
        const int32_t lo=q4(t.top),hi=q4(t.bottom),left=q4(t.left),right=q4(t.right);
        // Between two pixel centres in either direction: covers nothing.
        if(hi<8 || lo>height*16 || right<8 || left>width*16 || ((lo+7)>>4)>((hi-8)>>4) || ((left+7)>>4)>((right-8)>>4))return;
        auto &s=shots[count++];
        const float z0=t.z[0],z1=t.z[1],z2=t.z[2];
        for(int i=0;i<3;++i)s.corner[i]=uint32_t(q4(t.x[i])&0xffff)|uint32_t(q4(t.y[i]))<<16;
        s.z[0]=z0;s.z[1]=z1;s.z[2]=z2;s.color=color;
        const unsigned first=unsigned(std::max<int32_t>(0,lo)>>(shift+4)),last=unsigned(std::min<int32_t>(height*16-1,hi)>>(shift+4));
        s.first=first&31;s.last=last&31;s.layer=t.layer&7;s.deep=t.depth;
        s.whole=lo>=0 && lo>>(shift+4)==hi>>(shift+4);s.glass=blend!=0;panes+=s.glass;s.columns=s.whole?header(left,right)|blend:blend;
        auto &l=layers[t.layer];++l.count;l.deep=t.depth;
        l.near=std::fmin(l.near,std::fmin(z0,std::fmin(z1,z2)));l.far=std::fmax(l.far,std::fmax(z0,std::fmax(z1,z2)));
    }
};
inline uint16_t clear_color(float r,float g,float b) { // as render() stores the clear colour
    auto c=[](float v){return unsigned(std::min(1.f,std::max(0.f,v))*255+.5f);};
    return uint16_t((c(r)>>3)<<11|(c(g)>>2)<<5|c(b)>>3);
}
}
