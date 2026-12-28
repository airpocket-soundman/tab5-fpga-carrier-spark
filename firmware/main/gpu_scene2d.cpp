#include "gpu_scene2d.hpp"
#ifdef CONFIG_GPU_LAB_ALL_SCENES
#include "dock_gpu.hpp"
#include "strip_list.hpp"
#include "scene_2d.hpp"
#include "fire_fixed.h"
#include "../bringup/tab5/main/link_protocol.h"
#include "raster2d_protocol.h"
#include <algorithm>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>
#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#endif

namespace lab::gpu_scene2d {
namespace {
constexpr unsigned columns=(width+31)/32,rows=(height+31)/32,tile_count=columns*rows; // of the tile path
int64_t now() {
#ifdef ESP_PLATFORM
    return esp_timer_get_time();
#else
    return 0;
#endif
}
struct Bins {
    std::vector<unsigned> offsets,indices;
    unsigned shift=5; // a tile is 32 pixels wide and 1<<shift rows high
    template<class Fn> static void touches(const scene2d::Draw &d,unsigned shift,Fn fn) {
        const bool point=d.kind==scene2d::Kind::Pixel || d.kind==scene2d::Kind::Add;
        const int ax=d.x0,ay=d.y0,bx=point?ax:d.x1,by=point?ay:d.y1;
        if((ax^bx)>>5==0 && (ay^by)>>shift==0) { // both ends in one tile
            if(std::min(ax,bx)<width && std::min(ay,by)<height && ax>=0 && ay>=0)fn((unsigned(ay)>>shift)*columns+unsigned(ax)/32);
            return;
        }
        const int xmin=std::max(0,std::min(ax,bx)),xmax=std::min(width-1,std::max(ax,bx));
        const int ymin=std::max(0,std::min(ay,by)),ymax=std::min(height-1,std::max(ay,by));
        if(xmin>xmax || ymin>ymax) return;
        for(unsigned ty=unsigned(ymin)>>shift;ty<=unsigned(ymax)>>shift;++ty)
            for(unsigned tx=unsigned(xmin)/32;tx<=unsigned(xmax)/32;++tx) fn(ty*columns+tx);
    }
    void build(const std::vector<scene2d::Draw> &draws,unsigned row_shift) {
        shift=row_shift;const unsigned tile_count=columns*strip::count_of(shift);
        // Counted two places on: after the second pass, which moves each tile's place from its
        // beginning to its end, tile n owns offsets[n]..offsets[n+1].
        offsets.assign(tile_count+2,0);
        for(const auto &d:draws) touches(d,shift,[&](unsigned tile){++offsets[tile+2];});
        for(unsigned n=2;n<=tile_count+1;++n) offsets[n]+=offsets[n-1];
        if(indices.capacity()<8192)indices.reserve(8192); // large enough to lie in PSRAM
        indices.resize(offsets.back());
        // Visit source commands in order; overlapping overwrites/adds must
        // retain their original scene order within each tile.
        for(unsigned n=0;n<draws.size();++n) touches(draws[n],shift,[&](unsigned tile){indices[offsets[tile+1]++]=n;});
    }
};
struct State {
    scene2d::Scene geometry;
    std::vector<scene2d::Draw> draws;
    Bins bins;
    // The field of Flow, when the strips draw it (boxed); it is not in draws then.
    scene2d::Boxes boxes;bool boxed=false;
    // Keep transfer scratch out of the main task's limited stack. Only the tile path needs it.
    struct Scratch {uint16_t words[1024]{},records[640]{};};
    std::unique_ptr<Scratch> scratch;
    static unsigned tile_shift() {return dock_gpu::strip_negotiated()?strip::shift_now():5;}
    bool solve(const Request &r,Work &work) {
        boxed=r.scene==Scene::Flow && dock_gpu::strip_negotiated();boxes.rows=1u<<tile_shift();
        if(!geometry.prepare(r,draws,work,boxed?&boxes:nullptr))return false;
        bins.build(draws,tile_shift());return true;
    }
    Request prepared_request;Work prepared_work;bool prepared=false;
};
std::unique_ptr<State> saved_state;

// Writes the shapes of one strip. The device keeps the values of the last shape, so only what
// changes is sent. Each list begins without knowledge: it does not depend on the one before.
template<class Writer> class Shapes {
    static constexpr unsigned record=12;                  // words of the longest shape, with its column
    using Kind=scene2d::Kind;using B=scene2d::Boxes;
    Writer &writer;
    bool valid=false;int x0=0,y0=0,x1=0,y1=0;uint16_t ink=0;uint32_t added=0;Kind kind=Kind::Pixel;
    static uint16_t *head(uint16_t *p,unsigned count,unsigned op) {*p=uint16_t(0x3000|count<<8|op);return p+1;}
    static uint16_t *draw(uint16_t *p) {p=head(p,1,R2_DRAW);*p=0;return p+1;}
    bool open(unsigned column) {
        if(!writer.room(record) || !writer.column(column))return false;
        valid=false;return true;
    }
public:
    explicit Shapes(Writer &w):writer(w) {}
    void strip() {valid=false;}
    bool tile(unsigned column) {return writer.fits(record)?writer.column(column):open(column);}
    // Coordinates relative to the tile. add is the RGB888 of Kind::Add, color the RGB565 of the others.
    [[gnu::always_inline]] bool shape(unsigned column,Kind k,int ax,int ay,int bx,int by,uint16_t color,uint32_t add) {
        if(!writer.fits(record) && !open(column))return false;
        auto *p=writer.place();
        if(!valid) {
            p=head(p,8,R2_X0);
            *p++=uint16_t(ax);*p++=uint16_t(ay);*p++=uint16_t(bx);*p++=uint16_t(by);
            *p++=color;*p++=uint16_t(add>>8);*p++=uint16_t(add&255);*p++=uint16_t(k);
            valid=true;kind=k;x0=ax;y0=ay;x1=bx;y1=by;ink=color;added=add;
        } else {
            if(k!=kind) {p=head(p,1,R2_KIND);*p++=uint16_t(k);kind=k;}
            if(k==Kind::Line || k==Kind::Rect) {
                // One run from the first value that changes.
                auto *const start=p++;unsigned op=R2_X0;
                if(ax!=x0) {*p++=uint16_t(ax);*p++=uint16_t(ay);*p++=uint16_t(bx);*p++=uint16_t(by);}
                else if(ay!=y0) {op=R2_Y0;*p++=uint16_t(ay);*p++=uint16_t(bx);*p++=uint16_t(by);}
                else if(bx!=x1) {op=R2_X1;*p++=uint16_t(bx);*p++=uint16_t(by);}
                else {op=R2_Y1;*p++=uint16_t(by);}
                if(color!=ink)*p++=color;
                x0=ax;y0=ay;x1=bx;y1=by;ink=color;
                head(start,unsigned(p-start-1),op);
            } else {
                // The device reads one place, and either the colour or what is added.
                if(ax!=x0) {p=head(p,2,R2_X0);*p++=uint16_t(ax);*p++=uint16_t(ay);}
                else if(ay!=y0) {p=head(p,1,R2_Y0);*p++=uint16_t(ay);}
                x0=ax;y0=ay;
                if(k==Kind::Pixel) {if(color!=ink) {p=head(p,1,R2_COLOR);*p++=ink=color;}}
                else if(add!=added) {p=head(p,2,R2_ADD_RG);*p++=uint16_t(add>>8);*p++=uint16_t(add&255);added=add;}
            }
        }
        writer.filled(draw(p));return true;
    }
    // The boxes of a tile. The first goes the common way; from then on kind and list are known.
    bool boxes(unsigned column,const scene2d::Boxes &from,unsigned at,unsigned end) {
        while(at<end) {
            uint32_t last=from.list[at++];
            if(!shape(column,Kind::Rect,B::x0(last),B::y0(last),B::x1(last),B::y1(last),from.ink[B::tone(last)],0))return false;
            const uint32_t *box=from.list.data()+at,*const stop=box+std::min(end-at,writer.left()/record);
            auto *p=writer.place();
            for(;box<stop;++box) {
                const uint32_t now=*box,changed=now^last;last=now;
                // One value more when the colour changes as well.
                const unsigned inked=changed>>18?0x100:0;
                if(changed&0xf) {*p++=uint16_t((0x3400|R2_X0)+inked);*p++=uint16_t(B::x0(now));*p++=uint16_t(B::y0(now));*p++=uint16_t(B::x1(now));}
                else if(changed&0x1f00) {*p++=uint16_t((0x3300|R2_Y0)+inked);*p++=uint16_t(B::y0(now));*p++=uint16_t(B::x1(now));}
                else if(changed&0xf0) {*p++=uint16_t((0x3200|R2_X1)+inked);*p++=uint16_t(B::x1(now));}
                else *p++=uint16_t((0x3100|R2_Y1)+inked);
                *p++=uint16_t(B::y1(now));
                if(inked)*p++=from.ink[B::tone(now)];
                p=draw(p);
            }
            writer.filled(p);at=unsigned(box-from.list.data());
            x0=B::x0(last);y0=B::y0(last);x1=B::x1(last);y1=B::y1(last);ink=from.ink[B::tone(last)];
        }
        return true;
    }
};

struct Runtime {
    State &s;
    Work &work;
    bool (*cancel)(void *);
    void *context;
    void (*while_linked)(void *);
    void *while_linked_context;
    int64_t next_yield=now()+20000;
    bool cancelled() const {return cancel && cancel(context);}
    void fairness() {
#ifdef ESP_PLATFORM
        if(now()>=next_yield) {
            const auto start=now();vTaskDelay(1);work.host_yield_us+=now()-start;
            ++work.host_yield_count;next_yield=now()+20000;
        }
#endif
    }
    bool command(uint8_t op,uint16_t value=0) {
        if(cancelled() || !dock_gpu::command(op,value)) return false;
        fairness();return !cancelled();
    }
    bool batch(const std::vector<scene2d::Draw> &draws,const Bins &bins,unsigned tile,int tx,int ty) {
        unsigned count=0;
        auto flush=[&] {
            if(!count) return true;
            if(cancelled() || !dock_gpu::draw2d_batch(s.scratch->records,count)) return false;
            count=0;fairness();return !cancelled();
        };
        for(unsigned at=bins.offsets[tile];at<bins.offsets[tile+1];++at) {
            const auto &d=draws[bins.indices[at]];
            const int x0=d.x0-tx,y0=d.y0-ty,x1=d.x1-tx,y1=d.y1-ty;
            if(x0<-32768 || x0>32767 || y0<-32768 || y0>32767 ||
               x1<-32768 || x1>32767 || y1<-32768 || y1>32767) return false;
            const uint16_t values[10]={uint16_t(x0),uint16_t(y0),uint16_t(x1),uint16_t(y1),
                scene2d::pack(d.color),uint16_t(d.color>>8),uint16_t(d.color&255),uint16_t(d.kind),0,0};
            std::copy(values,values+10,s.scratch->records+10*count++);
            if(count==64 && !flush()) return false;
        }
        return flush();
    }
    bool read() {
        if(cancelled() || !dock_gpu::tile(0,s.scratch->words)) return false;
        fairness();return !cancelled();
    }
    void store(uint16_t *target,int tx,int ty) {
        const auto start=now();
        for(int y=0;y<32 && ty+y<height;++y)
            std::copy_n(s.scratch->words+y*32,std::min(32,width-tx),target+(ty+y)*width+tx);
        work.host_assembly_us+=now()-start;
    }
    template<class Fill> bool strips(Target t,Fill fill) {
        const auto before=dock_gpu::strip_stats();const auto list_begin=now();
        dock_gpu::StripSink sink;
        if(!sink.begin(cancel,context))return false;
        strip::Writer<dock_gpu::StripSink> writer(sink);bool ok=true;
        const unsigned shift=strip::shift_now(),strip_count=strip::count_of(shift);
        for(unsigned n=0;ok && n<strip_count;++n) {
            ok=writer.clear(n,0x0042);
            for(unsigned x=0;ok && x<columns;++x)ok=fill(writer,n*columns+x);
            ok=ok && writer.finish(n,t.color+(std::size_t(n)<<shift)*width);
        }
        host_times.list=uint32_t(now()-list_begin);
        if(ok && while_linked)while_linked(while_linked_context);
        ok=sink.end() && ok;
        const auto after=dock_gpu::strip_stats();
        work.strip_lists=uint32_t(after.lists-before.lists);work.strip_replies=uint32_t(after.replies-before.replies);
        work.strip_list_bytes=uint32_t(after.list_bytes-before.list_bytes);work.strip_reply_bytes=uint32_t(after.reply_bytes-before.reply_bytes);
        work.strip_device_cycles=uint32_t((after.device_units-before.device_units)*64);work.strip_link_us=after.busy_us-before.busy_us;
        return ok;
    }
    bool ordinary(const Request &r,Target t) {
        const auto prepare_start=now();
        const auto &p=s.prepared_request;
        if(s.prepared && p.scene==r.scene && p.load==r.load && p.frame==r.frame) {
            work.vertices=s.prepared_work.vertices;work.lines=s.prepared_work.lines;work.iterations=s.prepared_work.iterations;
        } else {
            if(!s.solve(r,work)) return false;
        }
        s.prepared=false;work.host_prepare_us+=now()-prepare_start;
        // Made ahead for the other kind of tiles, or boxes for the tile path, which draws from the
        // draws alone: made again. The run stands still, so its work is counted once.
        const unsigned shift=State::tile_shift();
        if(s.boxed && (!dock_gpu::strip_negotiated() || s.bins.shift!=shift)) {const auto solved=work.iterations;if(!s.solve(r,work))return false;work.iterations+=solved;}
        else if(s.bins.shift!=shift)s.bins.build(s.draws,shift);
        if(dock_gpu::strip_negotiated()) {
            using Writer=strip::Writer<dock_gpu::StripSink>;
            std::optional<Shapes<Writer>> shapes;
            return strips(t,[&](Writer &writer,unsigned tile) {
                if(!shapes)shapes.emplace(writer);
                const unsigned column=tile%columns;const int tx=int(column)*32,ty=int(tile/columns<<shift);
                if(!column)shapes->strip();
                const unsigned box=s.boxed?s.boxes.list[tile]:0,box_end=s.boxed?s.boxes.list[tile+1]:0;
                unsigned at=s.bins.offsets[tile];const unsigned end=s.bins.offsets[tile+1];
                if(box==box_end && at==end)return true;
                if(!shapes->tile(column) || !shapes->boxes(column,s.boxes,box,box_end))return false;
                for(;at<end;++at) {
                    const auto &d=s.draws[s.bins.indices[at]];
                    const int x0=d.x0-tx,y0=d.y0-ty,x1=d.x1-tx,y1=d.y1-ty;
                    if(x0<-32768 || x0>32767 || y0<-32768 || y0>32767 || x1<-32768 || x1>32767 || y1<-32768 || y1>32767)return false;
                    if(!shapes->shape(column,d.kind,x0,y0,x1,y1,scene2d::pack(d.color),d.color))return false;
                }
                return true;
            });
        }
        if(!s.scratch)s.scratch=std::make_unique<State::Scratch>();
        for(unsigned tile=0;tile<tile_count;++tile) {
            const int tx=int(tile%columns)*32,ty=int(tile/columns)*32;
            if(!command(TRI_CLEAR,0x0042) || !batch(s.draws,s.bins,tile,tx,ty) || !read()) return false;
            store(t.color,tx,ty);
        }
        return true;
    }
    bool fire(const Request &r,Target t) {
        if(!fire_fixed_valid(width,height,r.load)) return false;
        if(!command(FIRE_WIDTH,uint16_t(width)) || !command(FIRE_HEIGHT,uint16_t(height)) ||
           !command(FIRE_FRAME_LO,uint16_t(r.frame)) || !command(FIRE_FRAME_HI,uint16_t(r.frame>>16)) ||
           !command(FIRE_LOAD,uint16_t(r.load))) return false;
        work.iterations=width*height*(2+2*r.load);
        if(dock_gpu::strip_negotiated())return strips(t,[&](auto &writer,unsigned tile) {
            const uint16_t origin[2]={uint16_t(tile%columns*32),uint16_t(tile/columns<<strip::shift_now())};
            return writer.room(6) && writer.column(tile%columns) && writer.commands(FIRE_X,origin,2) && writer.command(FIRE_DRAW);
        });
        if(!s.scratch)s.scratch=std::make_unique<State::Scratch>();
        for(unsigned tile=0;tile<tile_count;++tile) {
            const int tx=int(tile%columns)*32,ty=int(tile/columns)*32;
            if(!command(FIRE_X,uint16_t(tx)) || !command(FIRE_Y,uint16_t(ty)) || !command(FIRE_DRAW) || !read()) return false;
            store(t.color,tx,ty);
        }
        return true;
    }
};
void counters(Work &work,const dock_gpu::Stats &before,const dock_gpu::Stats &after) {
    work.tx_phase_timer_calls=after.tx_phase_timer_calls-before.tx_phase_timer_calls;
    for(unsigned i=0;i<8;++i) work.tx_phase_us[i]=after.tx_phase_us[i]-before.tx_phase_us[i];
    for(unsigned i=0;i<9;++i) work.dma_phase_us[i]=after.dma_phase_us[i]-before.dma_phase_us[i];
    work.dma_read_count=after.dma_read_count-before.dma_read_count;
    work.dma_allocation_count=after.dma_allocation_count-before.dma_allocation_count;
    for(unsigned i=0;i<dma_activity::COUNT;++i) work.dma_activity.value[i]=after.dma_activity.value[i]-before.dma_activity.value[i];
    work.tile_read_count=after.tiles-before.tiles;
    work.tx_us=after.tx_us-before.tx_us;work.ready_wait_us=after.ready_wait_us-before.ready_wait_us;
    work.rx_us=after.rx_us-before.rx_us;work.turnaround_us=after.turnaround_us-before.turnaround_us;
    work.codec_us=after.codec_us-before.codec_us;work.sync_prefix_bytes=after.sync_prefix_bytes-before.sync_prefix_bytes;
    work.dma_internal_flush_us=after.dma_flush_total_us-before.dma_flush_total_us;
    work.transport_timing_available=true;
}
}
bool supported(Scene scene) {
    return scene==Scene::Wire || scene==Scene::Particles || scene==Scene::Galaxy || scene==Scene::Fire || scene==Scene::Flow;
}
bool prepare(const Request &r) {
    if(!saved_state || (r.scene!=Scene::Flow && r.scene!=Scene::Wire))return false;
    auto &s=*saved_state;s.prepared=false;s.prepared_work={};
    if(!s.solve(r,s.prepared_work))return false;
    s.prepared_request=r;s.prepared=true;return true;
}
bool render(const Request &r,Target t,Work &work,bool (*cancel)(void *),void *context,void (*while_linked)(void *),void *while_linked_context) {
    if(!supported(r.scene) || !t.color || !t.depth || r.load<0 || r.load>=load_count || !dock_gpu::all_scenes_negotiated()) return false;
    if(!saved_state) saved_state=std::make_unique<State>();
    auto &s=*saved_state;work={};
    const auto before=dock_gpu::stats();
    Runtime runtime{s,work,cancel,context,while_linked,while_linked_context};
    const bool ok=r.scene==Scene::Fire?runtime.fire(r,t):runtime.ordinary(r,t);
    if(!ok || runtime.cancelled()) return false;
    // Nothing reads the depth after a picture in strips (fpga_backend.cpp leaves it as well).
    if(!dock_gpu::strip_negotiated())std::fill_n(t.depth,width*height,uint16_t(0));
    counters(work,before,dock_gpu::stats());
    return true;
}
}
#else
namespace lab::gpu_scene2d {
bool supported(Scene) {return false;}
bool render(const Request &,Target,Work &,bool (*)(void *),void *) {return false;}
}
#endif
