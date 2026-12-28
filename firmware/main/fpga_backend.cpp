#ifdef ESP_PLATFORM
#include "esp_attr.h"
#else
#define EXT_RAM_BSS_ATTR
#endif
#include "lab.hpp"
#include "dock_gpu.hpp"
#include "scene_geometry.hpp"
#include "tile_bins.hpp"
#include "strip_list.hpp"
#include "fast_raster.hpp"
#include "cpu_overlay.hpp"
#include "host_prefill.hpp"
#include "fractal_sampling.hpp"
#ifdef CONFIG_GPU_LAB_ALL_SCENES
#include "gpu_scene2d.hpp"
#endif
#include "../bringup/tab5/main/link_protocol.h"
#ifdef CONFIG_GPU_LAB_FRAME_TIMING
#include "frame_timing.h"
#endif
#include <algorithm>
#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#endif
namespace lab {
bool Fpga::available(Scene scene) const {
    if(!dock_gpu::armed()) return false;
    if(scene==Scene::Polygon || scene==Scene::Mandelbrot || scene==Scene::Julia) return true;
#ifdef CONFIG_GPU_LAB_ALL_SCENES
    return dock_gpu::all_scenes_negotiated() && gpu_scene2d::supported(scene);
#else
    return false;
#endif
}
bool Fpga::prepare(const Request &r) {
    prepared_ok_=false;prepared_work_={};
#ifdef CONFIG_GPU_LAB_ALL_SCENES
    if(r.scene==Scene::Flow || r.scene==Scene::Wire)return gpu_scene2d::prepare(r);
#endif
    if(r.scene!=Scene::Polygon || model_scene_enabled() || !cube_triangles(r,prepared_,prepared_work_))return false;
    prepared_sorted_=dock_gpu::strip_negotiated() && strip::sorted.make(prepared_);
    prepared_request_=r;prepared_ok_=true;return true;
}
namespace {
// One sink for the picture that render() finishes, one for the picture sent behind it.
struct Sent {bool open=false;Request request;uint16_t *color=nullptr;Work work;uint32_t list_us=0;} sent;
dock_gpu::StripSink sinks[2];unsigned sink_now=0;
bool same_picture(const Request &a,const Request &b) {
    return a.scene==b.scene && a.polygon_demo==b.polygon_demo && a.load==b.load && a.frame==b.frame && a.part==b.part && a.near_faces_only==b.near_faces_only && a.effects==b.effects;
}
int64_t strip_clock() {
#ifdef ESP_PLATFORM
    return esp_timer_get_time();
#else
    return 0;
#endif
}
}
bool Fpga::sent_ahead() const {return sent.open;}
bool Fpga::send_ahead(uint16_t *color) {
    // Sprites and strips drawn by the CPU belong to one picture: not with two on their way.
    if(sent.open || !prepared_ok_ || !prepared_sorted_ || !color || strip::left_out.wanted || strip::front.count || cpu_overlay::early.picture)return false;
    auto &sink=sinks[sink_now^1];const auto begin=strip_clock();
    if(!sink.begin(nullptr,nullptr,true))return false;
    prepared_ok_=false;
    sent.request=prepared_request_;sent.color=color;sent.work=prepared_work_;sent.open=true;
    const bool ok=strip::triangles(prepared_,0x0042,color,sink,true);sink.seal();
    sent.list_us=uint32_t(strip_clock()-begin);
    if(!ok) {sink.end();sent.open=false;} // render() sees the failure of the link itself
    return ok;
}
static void drop_sent() { // the frame stays open
    if(!sent.open)return;
    auto &sink=sinks[sink_now^1];sink.rebind([](void *) {return true;},nullptr);sink.end();sent.open=false;
}
void Fpga::drop_ahead() {if(sent.open) {drop_sent();dock_gpu::end_frame();}}
bool Fpga::take_prepared(const Request &r,std::vector<GpuTriangle> &out,Work &work) {
    if(!prepared_ok_)return false;
    prepared_ok_=false;
    if(r.scene!=prepared_request_.scene || r.polygon_demo!=prepared_request_.polygon_demo || r.load!=prepared_request_.load || r.frame!=prepared_request_.frame || r.part!=prepared_request_.part || r.near_faces_only!=prepared_request_.near_faces_only || r.effects!=prepared_request_.effects)return false;
    out.swap(prepared_);work.triangles=prepared_work_.triangles;work.vertices=prepared_work_.vertices;return true;
}
bool Fpga::render(const Request &r,Target t,Work &work) {
    if(!fractal_request_valid(r))return false;
    if(sent.open && (!same_picture(r,sent.request) || t.color!=sent.color || !available(r.scene)))drop_ahead();
    const bool adopted=sent.open; // its lists are on their way, and the frame is still open
    if(!available(r.scene) || !t.color || !t.depth || r.load<0 || r.load>=load_count || (!adopted && !dock_gpu::begin_frame())) return false;
    const auto transport_before=dock_gpu::stats();
    struct FrameGuard { ~FrameGuard() { sinks[sink_now].end();if(!sent.open)dock_gpu::end_frame(); } } guard;
    if(adopted) {sent.open=false;sink_now^=1;}
#ifdef CONFIG_GPU_LAB_ALL_SCENES
    if(gpu_scene2d::supported(r.scene)) return gpu_scene2d::render(r,t,work,cancel_,context_,while_linked_,while_linked_context_);
#endif
    work={};
    auto cancelled=[&] { return cancel_ && cancel_(context_); };
#ifdef ESP_PLATFORM
    int64_t next_yield=esp_timer_get_time()+20000;
#endif
    auto fairness=[&] {
#ifdef ESP_PLATFORM
        if(esp_timer_get_time()>=next_yield) { const auto begin=esp_timer_get_time();vTaskDelay(1);work.host_yield_us+=esp_timer_get_time()-begin;++work.host_yield_count;next_yield=esp_timer_get_time()+20000; }
#endif
    };
    auto command=[&](uint8_t op,uint16_t value=0) {
        if(cancelled() || !dock_gpu::command(op,value)) return false;
        fairness();return true;
    };
    uint16_t info;
    if(!adopted && (!dock_gpu::command(TRI_INFO,0,&info) || info!=0x2020)) return false;
    if(r.scene==Scene::Polygon && r.polygon_demo!=PolygonDemo::Cubes && model_scene_enabled()) return false;
    const bool polygons=r.scene==Scene::Polygon;
    const bool use_model=r.scene==Scene::Polygon && r.polygon_demo==PolygonDemo::Cubes && model_scene_enabled();
    // The resident-model scene needs the opt-in transport mode and a device that
    // answers MODEL_CAPS. Any failure is reported; TRI_BATCH is never used instead.
    if(use_model && !dock_gpu::model_mode()) return false;
    const bool use_batch=dock_gpu::triangle_batch() && !use_model;
    const bool omit_empty=dock_gpu::empty_tiles();
    const bool use_bins=dock_gpu::tile_bins() && polygons && !use_model;
    if(!adopted && polygons && use_batch && (!dock_gpu::command(TRI_BATCH_CAPS,0,&info) || info!=0x0140)) return false;
    std::vector<ModelInstance> model_scene;
    if(use_model) {
        if(!dock_gpu::model_negotiated()) {
            uint16_t max_vertices=0,max_triangles=0;
            if(!dock_gpu::model_caps(&max_vertices,&max_triangles) || max_vertices<8 || max_triangles<12) return false;
        }
        if(!dock_gpu::model_resident()) {
            model_vertex_t vertices[8];model_triangle_t model_triangles[12];model_cube(vertices,model_triangles);
            if(!dock_gpu::model_load(vertices,8,model_triangles,12)) return false;
        }
    }
    const bool fractal=r.scene==Scene::Mandelbrot || r.scene==Scene::Julia;
    const int logical_width=fractal?int(fractal_source_width(r)):width,logical_height=fractal?int(fractal_source_height(r)):height;
    if(fractal)fractal_sample_work(r,work);
    if(fractal) {
        if(!dock_gpu::command(FRACTAL_INFO,0,&info)) return false;
        const unsigned version=info>>8;
        if((version!=1 && version!=2) || (info&3)!=3 || (version==2 && (info&12)!=12)) return false;
        if(vivid_fractals && !(info&0x10)) return false;
    }
    const bool device_timing=fractal && (info&4);
    bool accumulated_timing=false;
#ifdef CONFIG_GPU_LAB_FRAME_TIMING
    accumulated_timing=fractal && dock_gpu::frame_timing();
    if(accumulated_timing && (!device_timing || !dock_gpu::frame_timing_negotiated())) return false;
#endif
    work.device_timing_available=device_timing;
    if(device_timing) {
        uint16_t mhz=27; // Explicit legacy v1/0107 clock contract.
        if((info&8) && (!dock_gpu::command(FRACTAL_CLOCK_MHZ,0,&mhz) || mhz<1 || mhz>200)) return false;
        work.device_clock_hz=uint32_t(mhz)*1000000u;
    }
#ifdef ESP_PLATFORM
    const auto prepare_begin=esp_timer_get_time();
#endif
    std::vector<GpuTriangle> triangles;
    // A coarser LIVE fractal fills fewer strips, only their left part, and is spread afterwards.
    const bool use_strips=dock_gpu::strip_negotiated() && !use_model;
    bool sorted=false; // with the mesh, while the picture before was on its way
    if(adopted) {work.triangles=sent.work.triangles;work.vertices=sent.work.vertices;}
    else if(use_strips && !fractal && take_prepared(r,triangles,work))sorted=prepared_sorted_;
    else if(use_model) {if(!model_instances(r,model_scene,work)) return false;work.model_used=true;work.model_instances=uint32_t(model_scene.size());}
    else if(!fractal && !cube_triangles(r,triangles,work)) return false;
    // Opt-in (default OFF): the tile loop below overwrites every colour pixel and nothing
    // reads depth after this backend, so the full-frame zero fill can be omitted. Coverage
    // is verified after the loop; an incomplete frame is reported as failed, never shown.
    const bool skip_prefill=dock_gpu::host_prefill_skip();
    host_prefill::Coverage coverage;
    if(!skip_prefill && !use_strips) {std::fill(t.color,t.color+width*height,0);std::fill(t.depth,t.depth+width*height,0);}
    work.host_prefill_skipped=skip_prefill;work.host_prefill_skipped_bytes=host_prefill::skipped_bytes(skip_prefill,width,height);
#ifdef ESP_PLATFORM
    work.host_prepare_us=esp_timer_get_time()-prepare_begin;
#endif
    if(fractal) {
        const auto p=fractal_view(r);
        if(!fractal_config_valid(&p)) return false;
        const uint16_t shared[]={p.dx,p.dy,uint16_t(p.cx),uint16_t(p.cy),uint16_t(p.limit|(uint16_t(p.julia)<<8))};
        for(unsigned i=0;i<5;i++) if(!command(FRACTAL_DX+i,shared[i])) return false;
    }
#ifdef CONFIG_GPU_LAB_FRAME_TIMING
    if(accumulated_timing && !command(FRAME_TIMING_RESET)) return false;
#endif
    // One strip per reply: the whole command list is sent at once and the worker
    // receives strip N while this task prepares strip N+1.
    if(use_strips) {
        const auto strips_before=dock_gpu::strip_stats();
#ifdef ESP_PLATFORM
        const auto clock=[]{return esp_timer_get_time();};
#else
        const auto clock=[]{return std::int64_t(0);};
#endif
        const auto list_begin=clock();
        bool ok=false;
        auto &sink=sinks[sink_now];
        if(adopted) {sink.rebind(cancel_,context_);ok=true;}
        else if(!sink.begin(cancel_,context_))return false;
        if(adopted) {}
        else if(!fractal)ok=strip::triangles(triangles,0x0042,t.color,sink,sorted);
        else {
            strip::Writer<dock_gpu::StripSink> writer(sink);ok=true;
            const unsigned shift=strip::shift_now(),strips=strip::count_of(shift,unsigned(logical_height)),columns=unsigned(logical_width+31)/32;
            for(unsigned s=0;ok && s<strips;++s) {
                ok=writer.clear(s,0x0042);
                for(unsigned tile=0;ok && tile<columns;++tile) {
                    const auto p=fractal_view(r,int(tile)*32,int(s<<shift));
                    if(!fractal_config_valid(&p)) {ok=false;break;}
                    const uint16_t origin[2]={uint16_t(p.x0),uint16_t(p.y0)};
                    ok=writer.room(6) && writer.column(tile) && writer.commands(FRACTAL_X0,origin,2) && writer.command(FRACTAL_DRAW);
                }
                ok=ok && writer.finish(s,t.color+(std::size_t(s)<<shift)*width);
            }
        }
        host_times.list=adopted?sent.list_us:uint32_t(clock()-list_begin);
        sink.seal();
        if(ok && while_linked_)while_linked_(while_linked_context_);
        host_times.strips=0;
        if(ok && !fractal && strip::left_out.strips) { // the strips that the device was not asked for
            const auto draw_begin=clock();int rows=0;auto *scratch=fast_cpu.scratch?fast_cpu.scratch(0,rows):nullptr;
            static fast_raster::Picture picture;
            ok=scratch && strip::shift_now()==5 && picture.begin(triangles,0x0042,rows,strip::left_out.strips);
            for(int b=0;ok && b<picture.count();++b)if(strip::left_out.strips>>(b*rows/32)&1) {
                picture.band(b,scratch,t.color);
                const int top=b*rows;if(const auto *over=cpu_overlay::early.picture)over->rows(t.color+top*width,top,std::min(rows,height-top));
            }
            host_times.strips=uint32_t(clock()-draw_begin);
        }
        const auto wait_begin=clock();
        ok=sink.end() && ok;
        host_times.wait=uint32_t(clock()-wait_begin);
        if(!ok) {drop_sent();return false;}
        if(fractal)fractal_spread(t.color,unsigned(logical_width),unsigned(logical_height),r.fractal_scale);
        coverage.add(width,height);
        const auto strips_after=dock_gpu::strip_stats();
        work.strip_lists=uint32_t(strips_after.lists-strips_before.lists);
        work.strip_replies=uint32_t(strips_after.replies-strips_before.replies);
        work.strip_list_bytes=uint32_t(strips_after.list_bytes-strips_before.list_bytes);
        work.strip_reply_bytes=uint32_t(strips_after.reply_bytes-strips_before.reply_bytes);
        work.strip_device_cycles=uint32_t((strips_after.device_units-strips_before.device_units)*64);
        work.strip_link_us=strips_after.busy_us-strips_before.busy_us;
        if(device_timing && !accumulated_timing)work.device_cycles=work.strip_device_cycles;
    }
    TileBins bins;
    if(use_bins && !use_strips) {
#ifdef ESP_PLATFORM
        const auto bin_begin=esp_timer_get_time();
#endif
        if(!bins.build(triangles,width,height)) return false;
#ifdef ESP_PLATFORM
        work.tile_bin_prepare_us=esp_timer_get_time()-bin_begin;work.host_prepare_us+=work.tile_bin_prepare_us;
#endif
        work.tile_bins_used=true;work.tile_bin_tiles=bins.tiles();work.tile_bin_references=bins.references();
        work.tile_bin_requested_peak_bytes=bins.requested_peak_bytes();work.tile_bin_retained_bytes=bins.retained_bytes();work.tile_bin_heap_peak_bytes=bins.heap_peak_bytes();
    }
    auto intersects=[](const GpuTriangle &tri,int tx,int ty) {
        const auto xmin=std::min({tri.v[0].x,tri.v[1].x,tri.v[2].x}),xmax=std::max({tri.v[0].x,tri.v[1].x,tri.v[2].x});
        const auto ymin=std::min({tri.v[0].y,tri.v[1].y,tri.v[2].y}),ymax=std::max({tri.v[0].y,tri.v[1].y,tri.v[2].y});
        return !(xmax<tx*16 || xmin>=(tx+32)*16 || ymax<ty*16 || ymin>=(ty+32)*16);
    };
    struct QueueGuard {
        dock_gpu::FrameBatchQueue *queue=nullptr;
        ~QueueGuard() { if(queue) dock_gpu::frame_batch_queue_end(queue,true); }
    } queued;
    if(!use_strips && use_batch && polygons && dock_gpu::frame_batch_queue_enabled()) {
        queued.queue=dock_gpu::frame_batch_queue_begin(cancel_,context_);
        if(!queued.queue) return false;
        unsigned capacity=unsigned(triangles.size());
        if(use_bins) {
            capacity=0;
            for(unsigned tile=0;tile<bins.tiles();++tile)capacity=std::max(capacity,bins.end(tile)-bins.begin(tile));
        }
        if(!dock_gpu::frame_batch_tile_capacity(queued.queue,capacity)) return false;
        work.polygon_queue_used=true;work.polygon_queue_requested_capacity=capacity;
    }
    auto tile_record=[](const GpuTriangle &tri,int tx,int ty,uint16_t *out) {
        for(unsigned v=0;v<3;++v) {
            out[2*v]=uint16_t(tri.v[v].x-tx*16);
            out[2*v+1]=uint16_t(tri.v[v].y-ty*16);
            out[6+v]=uint16_t(tri.v[v].z);
        }
        out[9]=tri.color;
    };
    auto assemble_tile=[&](const uint16_t *words,int tx,int ty) {
#ifdef ESP_PLATFORM
        const auto begin=esp_timer_get_time();
#endif
        if(fractal && r.fractal_scale!=1) {
            const unsigned w=unsigned(std::min(32,logical_width-tx)),h=unsigned(std::min(32,logical_height-ty));
            for(unsigned y=0;y<h;++y)for(unsigned x=0;x<w;++x)fractal_sample_store(t,unsigned(tx)+x,unsigned(ty)+y,words[y*32+x],r.fractal_scale);
            const unsigned ow=std::min(w*r.fractal_scale,unsigned(width)-unsigned(tx)*r.fractal_scale),oh=std::min(h*r.fractal_scale,unsigned(height)-unsigned(ty)*r.fractal_scale);
            coverage.add(ow,oh);
#ifdef ESP_PLATFORM
            work.host_assembly_us+=esp_timer_get_time()-begin;
#endif
            fairness();return;
        }
        const unsigned w=unsigned(std::min(32,width-tx)),h=unsigned(std::min(32,height-ty));
        for(unsigned y=0;y<h;++y)std::copy_n(words+32*y,w,t.color+(ty+y)*width+tx);
        coverage.add(w,h);
#ifdef ESP_PLATFORM
        work.host_assembly_us+=esp_timer_get_time()-begin;
#endif
        fairness();
    };
    struct PendingTile {dock_gpu::FrameTileSlot *slot=nullptr;int x=0,y=0;};
    PendingTile pending[2];unsigned pending_head=0,pending_count=0;
    auto collect_tile=[&]() {
        auto &item=pending[pending_head];
        const auto *words=dock_gpu::frame_batch_tile_wait(queued.queue,item.slot);
        if(!words || cancelled()) return false;
        assemble_tile(words,item.x,item.y);
        if(!dock_gpu::frame_batch_tile_release(queued.queue,item.slot)) return false;
        item.slot=nullptr;pending_head=(pending_head+1)%2;--pending_count;
        return true;
    };
    if(!use_strips) for(int ty=0;ty<logical_height;ty+=32) for(int tx=0;tx<logical_width;tx+=32) {
        if(cancelled()) return false;
        const unsigned bin_tile=use_bins?bins.tile(tx,ty):0;
        const bool empty_candidate=!fractal && omit_empty && (use_model?
            std::none_of(model_scene.begin(),model_scene.end(),[&](const ModelInstance &inst){return model_instance_touches_tile(inst,tx/32,ty/32);}):
            use_bins?bins.begin(bin_tile)==bins.end(bin_tile):
            std::none_of(triangles.begin(),triangles.end(),[&](const GpuTriangle &tri){return intersects(tri,tx,ty);}));
        if(empty_candidate) {
            const unsigned visible_width=std::min(32,width-tx),visible_height=std::min(32,height-ty);
            for(unsigned y=0;y<visible_height;++y) {
                std::fill_n(t.color+(ty+y)*width+tx,visible_width,uint16_t(0x0042));
                std::fill_n(t.depth+(ty+y)*width+tx,visible_width,uint16_t(0));
            }
            ++work.known_clear_tiles;work.known_clear_pixels+=visible_width*visible_height;coverage.add(visible_width,visible_height);
            work.known_clear_saved_framed_bytes+=16+(dock_gpu::readout_tile()?2066:82*visible_height);
            fairness();continue;
        }
        if(queued.queue) {
            auto *slot=dock_gpu::frame_batch_tile_acquire(queued.queue);
            if(!slot) return false;
            auto *records=dock_gpu::frame_batch_tile_records(slot);
            if(!records) return false;
            unsigned count=0;
            const unsigned first=use_bins?bins.begin(bin_tile):0,last=use_bins?bins.end(bin_tile):unsigned(triangles.size());
            for(unsigned at=first;at<last;++at) {
                if(cancelled()) return false;
                const auto &tri=triangles[use_bins?bins.index(at):at];
                if(!use_bins && !intersects(tri,tx,ty)) continue;
                if(count==dock_gpu::frame_batch_tile_max_triangles) return false;
                tile_record(tri,tx,ty,records+10*count++);
            }
            if(!dock_gpu::frame_batch_tile_submit(queued.queue,slot,count)) return false;
            pending[(pending_head+pending_count)%2]={slot,tx,ty};++pending_count;
            // Prepare the following tile and assemble the previous result while
            // one worker owns CLEAR, all batches and CRC-checked tile readback.
            if(pending_count==2 && !collect_tile()) return false;
            continue;
        }
        if(fractal) {
            const auto p=fractal_view(r,tx,ty);
            if(!fractal_config_valid(&p)) return false;
            if(!command(FRACTAL_X0,uint16_t(p.x0)) || !command(FRACTAL_Y0,uint16_t(p.y0))) return false;
            if(!command(FRACTAL_DRAW)) return false;
            if(device_timing && !accumulated_timing) {
                uint16_t low,high;
                if(cancelled() || !dock_gpu::command(FRACTAL_CYCLES_LO,0,&low) || !dock_gpu::command(FRACTAL_CYCLES_HI,0,&high)) return false;
                work.device_cycles+=uint32_t(low)|(uint32_t(high)<<16);
                fairness();
            }
        } else if(use_model) {
            if(!command(TRI_CLEAR,0x0042)) return false;
            bool touched=false;
            for(size_t n=0;n<model_scene.size();++n) {
                if(!model_instance_touches_tile(model_scene[n],tx/32,ty/32)) continue;
                touched=true;
                uint16_t drawn=0,skipped=0;
                if(cancelled() || !dock_gpu::model_pose(model_scene[n].pose) || !dock_gpu::model_draw(uint8_t(tx/32),uint8_t(ty/32),&drawn,&skipped)) return false;
                work.model_drawn_triangles+=drawn;work.model_skipped_triangles+=skipped;
                fairness();
            }
            if(!touched) ++work.model_tiles_without_instance;
        } else {
            if(!command(TRI_CLEAR,0x0042)) return false;
            uint16_t batch_records[640];unsigned batch_count=0;
            auto submit_batch=[&]() {
                if(!batch_count) return true;
                if(cancelled() || !dock_gpu::triangles(batch_records,batch_count)) return false;
                batch_count=0;fairness();return true;
            };
            const unsigned first=use_bins?bins.begin(bin_tile):0;
            const unsigned last=use_bins?bins.end(bin_tile):unsigned(triangles.size());
            for(unsigned at=first;at<last;++at) {
                const auto &tri=triangles[use_bins?bins.index(at):at];
                if(!use_bins && !intersects(tri,tx,ty)) continue;
                const uint16_t values[10]={uint16_t(tri.v[0].x-tx*16),uint16_t(tri.v[0].y-ty*16),uint16_t(tri.v[1].x-tx*16),uint16_t(tri.v[1].y-ty*16),uint16_t(tri.v[2].x-tx*16),uint16_t(tri.v[2].y-ty*16),uint16_t(tri.v[0].z),uint16_t(tri.v[1].z),uint16_t(tri.v[2].z),tri.color};
                if(use_batch) {
                    std::copy(values,values+10,batch_records+10*batch_count++);
                    if(batch_count==64 && !submit_batch()) return false;
                } else {
                    for(unsigned i=0;i<10;++i) if(!command(TRI_AX+i,values[i])) return false;
                    if(!command(TRI_DRAW)) return false;
                }
            }
            if(use_batch && !submit_batch()) return false;
        }
        static EXT_RAM_BSS_ATTR uint16_t tile_words[1024];
        const bool bulk=dock_gpu::readout_tile();
        if(bulk && (cancelled() || !dock_gpu::tile(0,tile_words))) return false;
        if(bulk) {assemble_tile(tile_words,tx,ty);continue;}
        const unsigned visible_width=unsigned(std::min(32,logical_width-tx));
        for(int y=0;y<32 && ty+y<logical_height;++y) {
            uint16_t row[32];
            if(cancelled()) return false;
            if(!dock_gpu::row(y,0,row)) return false;
#ifdef ESP_PLATFORM
            const auto assembly_begin=esp_timer_get_time();
#endif
            if(fractal && r.fractal_scale!=1) {
                for(unsigned x=0;x<visible_width;++x)fractal_sample_store(t,unsigned(tx)+x,unsigned(ty+y),row[x],r.fractal_scale);
                coverage.add(std::min(visible_width*r.fractal_scale,unsigned(width)-unsigned(tx)*r.fractal_scale),std::min(unsigned(r.fractal_scale),unsigned(height)-unsigned(ty+y)*r.fractal_scale));
            }else {std::copy_n(row,visible_width,t.color+(ty+y)*width+tx);coverage.add(visible_width,1);}
#ifdef ESP_PLATFORM
            work.host_assembly_us+=esp_timer_get_time()-assembly_begin;
#endif
            fairness();
        }
        fairness();
    }
    while(pending_count)if(!collect_tile()) return false;
    if(queued.queue && !dock_gpu::frame_batch_queue_end(queued.queue,false)) return false;
#ifdef CONFIG_GPU_LAB_FRAME_TIMING
    if(accumulated_timing) {
        uint16_t low=0,high=0;
        if(cancelled() || !dock_gpu::command(FRAME_TIMING_LO,0,&low) || !dock_gpu::command(FRAME_TIMING_HI,0,&high)) return false;
        work.device_cycles=uint32_t(low)|(uint32_t(high)<<16);
    }
#endif
    if(skip_prefill && !coverage.complete(width,height)) return false;
    const auto transport_after=dock_gpu::stats();
    work.tx_phase_timer_calls=transport_after.tx_phase_timer_calls-transport_before.tx_phase_timer_calls;
    for(unsigned i=0;i<8;i++) work.tx_phase_us[i]=transport_after.tx_phase_us[i]-transport_before.tx_phase_us[i];
    for(unsigned i=0;i<9;i++) work.dma_phase_us[i]=transport_after.dma_phase_us[i]-transport_before.dma_phase_us[i];
    work.dma_read_count=transport_after.dma_read_count-transport_before.dma_read_count;
    work.dma_allocation_count=transport_after.dma_allocation_count-transport_before.dma_allocation_count;
    for(unsigned i=0;i<dma_activity::COUNT;i++) work.dma_activity.value[i]=transport_after.dma_activity.value[i]-transport_before.dma_activity.value[i];
    work.tile_read_count=transport_after.tiles-transport_before.tiles;
    work.model_load_count=uint32_t(transport_after.model_loads-transport_before.model_loads);
    work.model_pose_count=uint32_t(transport_after.model_poses-transport_before.model_poses);
    work.model_draw_count=uint32_t(transport_after.model_draws-transport_before.model_draws);
    work.model_load_us=transport_after.model_load_us-transport_before.model_load_us;
    work.model_pose_us=transport_after.model_pose_us-transport_before.model_pose_us;
    work.model_draw_us=transport_after.model_draw_us-transport_before.model_draw_us;
    work.tx_us=transport_after.tx_us-transport_before.tx_us;
    work.ready_wait_us=transport_after.ready_wait_us-transport_before.ready_wait_us;
    work.rx_us=transport_after.rx_us-transport_before.rx_us;
    work.turnaround_us=transport_after.turnaround_us-transport_before.turnaround_us;
    work.codec_us=transport_after.codec_us-transport_before.codec_us;
    work.sync_prefix_bytes=transport_after.sync_prefix_bytes-transport_before.sync_prefix_bytes;
    work.dma_internal_flush_us=transport_after.dma_flush_total_us-transport_before.dma_flush_total_us;
    work.transport_timing_available=true;
    return true;
}
}
