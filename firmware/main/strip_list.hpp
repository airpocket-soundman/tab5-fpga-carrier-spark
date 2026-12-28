#pragma once
// Command lists for one 640x32 or 640x16 strip (see fpga strip_list.v). Portable: the PC tests
// decode the same words. Coordinates are Q12.4 relative to the strip origin.
#include "scene_geometry.hpp"
#include "strip_height.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
namespace lab::strip {
constexpr unsigned word_limit=3072,columns=(width+31)/32;
constexpr unsigned triangle_words=12;
constexpr unsigned rows(unsigned strip,unsigned shift) {return std::min(1u<<shift,height-(strip<<shift));}
// A triangle in 32-bit Q12.4: the device format never needs more, and the application core
// converts 64-bit integers to float in software.
struct Flat {
    std::int32_t x[3],y[3];std::uint16_t z[3],color;
};
inline Flat flatten(const GpuTriangle &t) {
    Flat f;
    for(unsigned i=0;i<3;++i) {f.x[i]=std::int32_t(t.v[i].x);f.y[i]=std::int32_t(t.v[i].y);f.z[i]=std::uint16_t(t.v[i].z);}
    f.color=t.color;return f;
}
// Pixel columns the triangle can touch inside the rows of the strip (1<<shift rows). Conservative
// by at least 1/16 pixel; false when it cannot touch any.
inline bool span(const Flat &t,int strip,unsigned shift,unsigned &x0,unsigned &x1) {
    const std::int32_t deep=16<<shift,top=strip*deep,bottom=top+deep;
    std::int32_t lo=INT32_MAX,hi=INT32_MIN;
    for(unsigned i=0;i<3;++i) {
        const unsigned n=i==2?0:i+1;
        const std::int32_t ax=t.x[i],ay=t.y[i],bx=t.x[n],by=t.y[n];
        if(ay>=top && ay<=bottom) {lo=std::min(lo,ax);hi=std::max(hi,ax);}
        for(const std::int32_t edge:{top,bottom})if((ay<edge)!=(by<edge)) {
            // Truncation is off by less than one unit; the margin below covers it.
            const std::int64_t product=std::int64_t(bx-ax)*(edge-ay);
            const std::int32_t step=product==std::int32_t(product)?std::int32_t(product)/(by-ay):std::int32_t(product/(by-ay));
            lo=std::min(lo,ax+step-1);hi=std::max(hi,ax+step+1);
        }
    }
    if(lo>hi)return false;
    const std::int32_t first=(lo-1)>>4,last=(hi+1)>>4;
    if(last<0 || first>=width)return false;
    x0=unsigned(std::max<std::int32_t>(0,first));x1=unsigned(std::min<std::int32_t>(width-1,last));return true;
}
inline bool span(const GpuTriangle &t,int strip,unsigned shift,unsigned &x0,unsigned &x1) {return span(flatten(t),strip,shift,x0,x1);}
inline bool encodable(const GpuTriangle &t) {
    for(const auto &v:t.v)if(v.x<-32768 || v.x>32767 || v.y-int((height-1)&~15)*16<-32768 || v.y>32767 || v.z<0 || v.z>65535)return false;
    return true;
}
// Translucent triangles in front of everything else, sent after the picture's own. Only for a circuit with
// blended triangles (dock_gpu::strip_blend()). blend: word 1 [15:10], alpha with the weight of the colour.
struct Front {static constexpr unsigned most=32;Flat t[most];unsigned count=0,blend=0;};
inline Front front;
constexpr unsigned alpha_blend(unsigned weight) {return 16u|(weight-1);}
// Strips that the device does not draw (bit s): the caller makes them. wanted: how many, chosen by their triangles.
struct Left {unsigned wanted=0;bool heavy=false;std::uint32_t strips=0;};
inline Left left_out;
// Sink: uint16_t *acquire(); bool submit(uint16_t *words,unsigned count,unsigned rows,uint16_t *pixels).
// rows==0 submits a partial list that only changes the strip held by the device.
template<class Sink> class Writer {
    Sink &sink;uint16_t *words=nullptr;unsigned count=0;
    const unsigned shift=shift_now();
    void pack(std::uint16_t *to,std::uint32_t columns,const std::uint32_t *corner,const std::uint32_t *depth,unsigned strip) const {
        const std::uint32_t down=std::uint32_t(strip)<<(20+shift); // 16 per row, in the upper half
        const std::uint32_t w[6]={columns,corner[0]-down,corner[1]-down,corner[2]-down,depth[0],depth[1]};
        std::memcpy(__builtin_assume_aligned(to,4),w,sizeof w);
    }
    bool append(const std::uint16_t *w) {
        if(!room(triangle_words))return false;
        std::memcpy(words+count,w,triangle_words*2);count+=triangle_words;return true;
    }
public:
    explicit Writer(Sink &s):sink(s){}
    bool fits(unsigned need) const {return words && count+need+1<=word_limit;}
    bool room(unsigned need) {
        if(fits(need))return true;
        if(words) {auto *full=words;words=nullptr;if(!sink.submit(full,count,0,nullptr))return false;}
        count=0;words=sink.acquire();return words!=nullptr;
    }
    // For long runs of small records: the next free word, for as many as fits() allows, and
    // the word after the last one written.
    unsigned left() const {return words?word_limit-1-count:0;}
    uint16_t *place() const {return words+count;}
    void filled(const uint16_t *end) {count=unsigned(end-words);}
    bool clear(unsigned strip,uint16_t color) {
        if(!room(2))return false;
        words[count++]=uint16_t(0x1000|(rows(strip,shift)-1));words[count++]=color;return true;
    }
    bool triangle(const GpuTriangle &t,unsigned strip) {return triangle(flatten(t),strip);}
    bool triangle(const Flat &t,unsigned strip,unsigned blend=0) {
        unsigned x0=0,x1=0;
        if(!span(t,int(strip),shift,x0,x1))return true;
        if(!room(triangle_words))return false;
        auto *w=words+count;count+=triangle_words;
        *w++=uint16_t(0x2000|x0);*w++=uint16_t(x1|blend<<10);
        for(unsigned i=0;i<3;++i) {*w++=uint16_t(t.x[i]);*w++=uint16_t(t.y[i]-(std::int32_t(strip)<<(4+shift)));}
        for(unsigned i=0;i<3;++i)*w++=t.z[i];
        *w=t.color;return true;
    }
    // A triangle worked out before: the first two words as one number (0x2000|x0 and x1),
    // the corners as x|y<<16 (Q12.4, y from the top of the picture), then z0|z1<<16 and
    // z2|color<<16. The same twelve words as triangle(), written as six.
    bool packed(std::uint32_t columns,const std::uint32_t *corner,const std::uint32_t *depth,unsigned strip) {
        if(count&1) {alignas(4) std::uint16_t w[triangle_words];pack(w,columns,corner,depth,strip);return append(w);}
        if(!room(triangle_words))return false;
        pack(words+count,columns,corner,depth,strip);count+=triangle_words;return true;
    }
    bool column(unsigned tile) {if(!room(1))return false;words[count++]=uint16_t(0x4000|tile);return true;}
    // Consecutive opcodes starting at first, one value each. The tile column survives a
    // full list only when the caller repeats column(), so ask for room() first.
    bool commands(uint8_t first,const uint16_t *values,unsigned n) {
        if(!room(n+1))return false;
        words[count++]=uint16_t(0x3000|n<<8|first);
        for(unsigned i=0;i<n;++i)words[count++]=values[i];
        return true;
    }
    bool command(uint8_t op,uint16_t value=0) {return commands(op,&value,1);}
    bool finish(unsigned strip,uint16_t *pixels) {
        if(!room(1))return false;
        words[count++]=uint16_t(0xf000|rows(strip,shift));
        auto *full=words;words=nullptr;const auto n=count;count=0;
        return sink.submit(full,n,rows(strip,shift),pixels);
    }
};
// The triangles of a picture by strip. One pass reads the mesh; each strip then visits only its own
// triangles, in order. Can be made before the picture's turn: its first list then leaves at once.
struct Sorted {
    std::vector<Flat> flat;std::vector<std::uint16_t> order;unsigned at[most_strips+1]{},shift=0;
    bool make(const std::vector<GpuTriangle> &list);
};
inline Sorted sorted;
inline bool Sorted::make(const std::vector<GpuTriangle> &list) {
    shift=shift_now();const unsigned shift=this->shift,strip_count=count_of(shift);
    std::fill(std::begin(at),std::end(at),0u);
    if(list.size()>65535)return false;
    flat.resize(list.size());
    // The strips with a pixel centre inside the triangle's box: none for a triangle between the
    // centres. The device would find no pixel there either.
    auto range=[shift](const Flat &f,int &first,int &last) {
        const auto low=std::min(f.y[0],std::min(f.y[1],f.y[2])),high=std::max(f.y[0],std::max(f.y[1],f.y[2]));
        const auto near=std::min(f.x[0],std::min(f.x[1],f.x[2])),far=std::max(f.x[0],std::max(f.x[1],f.x[2]));
        const int top=std::max<int>(0,int(low+7)>>4),bottom=std::min<int>(height-1,int(high-8)>>4);
        const bool any=top<=bottom && std::max<int>(0,int(near+7)>>4)<=std::min<int>(width-1,int(far-8)>>4);
        first=any?top>>shift:0;last=any?bottom>>shift:-1;
    };
    for(std::size_t i=0;i<list.size();++i) {
        if(!encodable(list[i]))return false;
        flat[i]=flatten(list[i]);
        int first,last;range(flat[i],first,last);
        for(int s=first;s<=last;++s)++at[s+1];
    }
    for(unsigned s=0;s<strip_count;++s)at[s+1]+=at[s];
    order.resize(at[strip_count]);
    unsigned next[most_strips];std::copy(at,at+strip_count,next);
    for(std::size_t i=0;i<list.size();++i) {
        int first,last;range(flat[i],first,last);
        for(int s=first;s<=last;++s)order[next[s]++]=std::uint16_t(i);
    }
    return true;
}
// ready: sorted was made from this very list.
template<class Sink> bool triangles(const std::vector<GpuTriangle> &list,uint16_t color,uint16_t *frame,Sink &sink,bool ready=false) {
    const unsigned shift=shift_now(),strip_count=count_of(shift);
    if(!(ready && sorted.shift==shift && sorted.flat.size()==list.size()) && !sorted.make(list))return false;
    const auto &flat=sorted.flat;const auto &order=sorted.order;const auto &at=sorted.at;
    left_out.strips=0;
    for(unsigned n=0;n<std::min(left_out.wanted,strip_count);++n) {
        int best=-1;const auto held=[&](int s) {return at[s+1]-at[s];};
        for(unsigned s=0;s<strip_count;++s)if(!(left_out.strips>>s&1) && (best<0 || (left_out.heavy?held(int(s))>held(best):held(int(s))<held(best))))best=int(s);
        left_out.strips|=1u<<best;
    }
    Writer<Sink> writer(sink);
    for(unsigned s=0;s<strip_count;++s) {
        if(left_out.strips>>s&1)continue;
        if(!writer.clear(s,color))return false;
        for(unsigned i=at[s];i<at[s+1];++i)if(!writer.triangle(flat[order[i]],s))return false;
        for(unsigned i=0;i<front.count;++i)if(!writer.triangle(front.t[i],s,front.blend))return false;
        if(!writer.finish(s,frame+(std::size_t(s)<<shift)*width))return false;
    }
    return true;
}
}
