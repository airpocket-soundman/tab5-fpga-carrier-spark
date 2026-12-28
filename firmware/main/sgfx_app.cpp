#include "sgfx_app.hpp"
#include "sgfx_scenes.hpp"
#include "sgfx_tap.hpp"
#include "dock_gpu.hpp"
#include "usb_api.hpp"
#include "bsp/esp-bsp.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <atomic>
#include <cstdio>
#include <cstring>
namespace lab::sgfx {
namespace {
#ifdef CONFIG_SHAPOGFX_PIE
constexpr bool simd_built=true;
#else
constexpr bool simd_built=false;
#endif
constexpr const char *renderer_names[3]={"cpu","fpga","share"};
enum class Renderer {Cpu,Fpga,Share}; // Share only when asked for: it was slower than the other two on the device (STATUS.md)
struct Settings {
    bool on=false,running=true,realtime=true,overlap=true,simd=true,share_helper=false;
    Renderer renderer=Renderer::Cpu;SceneId scene=SceneId::City;
    int load=0,rows=8,cores=2,build_cores=2;double frame=0,step=1;
    uint32_t version=0; // changes with every command
};
Settings wish;          // display lock
bool redraw=false;      // display lock: one picture although paused
struct Comparison {
    bool pending=false;Settings a,b;
    // The answer
    bool ok=false;uint32_t different=0,large=0,edges=0,strips[strip::most_strips]{};int fpga_strips[2]{};char error[64]{};
};
Comparison comparison;SemaphoreHandle_t compared=nullptr;

struct Times {
    uint32_t vertex=0,sort=0,draw=0,encode=0,wait=0,show=0,total=0,ahead=0,core[2]{};
    uint32_t triangles=0,references=0,fpga_strips=0,cpu_strips=0,lists=0,list_bytes=0,link_busy=0,unsupported=0,rebuilt=0,helped=0;
};
struct Report {
    Times last;double sum[11]{};uint32_t frames=0;int64_t since=0,latest=0;double shown_frame=0;
    g3::Stats stats{};uint32_t dropped=0,relinks=0;char error[64]="none";
    int rows=0;uint32_t band_bytes=0,arena_bytes=0,helper_stack_free=0;
} report;
portMUX_TYPE report_lock=portMUX_INITIALIZER_UNLOCKED;

// ---- memory, taken at the first start and kept
// The triangle buffer: tables for `primitives` triangles, then the records of the core that
// builds and those of the one that helps. The largest scene (gallery, load 2) needs 3800
// triangles and 400 KB in all, so any split of the work fits.
constexpr std::size_t arena_bytes=1024*1024,part_records=400*1024;constexpr int primitives=8000;
struct Slot {g3::Graphics3D g;Capture capture;void *arena=nullptr;bool ready=false,library=false;uint32_t version=0;double frame=0;Times built;} slots[2];
Scenes scenes;
uint8_t *band[2]{};int band_rows=0;
TaskHandle_t helper=nullptr;SemaphoreHandle_t helper_done=nullptr;
struct Call {void (*work)(void *)=nullptr;void *argument=nullptr;} call; // written while the helper waits
void run_helper(void (*work)(void *),void *argument) {call={work,argument};xTaskNotifyGive(helper);}
void wait_helper() {xSemaphoreTake(helper_done,portMAX_DELAY);}
Team team;Capture part_capture;
void *external(std::size_t n) {return heap_caps_aligned_alloc(64,(n+63)&~std::size_t(63),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);}

// ---- strips of the picture being drawn
struct Job {
    Slot *slot=nullptr;uint16_t *out=nullptr;
    // Light strips first; the processors take from the front, the FPGA from the back.
    uint8_t queue[strip::most_strips]{};int low=0,high=0;unsigned shift=5;
    std::atomic<uint32_t> busy[2]{},drawn{0};
} job;
portMUX_TYPE job_lock=portMUX_INITIALIZER_UNLOCKED;
int take_front() {
    int s=-1;portENTER_CRITICAL(&job_lock);if(job.low<job.high)s=job.queue[job.low++];portEXIT_CRITICAL(&job_lock);return s;
}
int take_back(unsigned refused) {
    int s=-1;portENTER_CRITICAL(&job_lock);
    if(job.low<job.high && !(refused>>job.queue[job.high-1]&1))s=job.queue[--job.high];
    portEXIT_CRITICAL(&job_lock);return s;
}
int left() {portENTER_CRITICAL(&job_lock);const int n=job.high-job.low;portEXIT_CRITICAL(&job_lock);return n;}

template<class Between> void draw_strip(int ctx,int s,Between &&between) {
    const auto begin=esp_timer_get_time();int64_t away=0;
    const int top=s<<job.shift,bottom=top+int(strip::rows(unsigned(s),job.shift));auto &g=job.slot->g;
    const int step=band[ctx]?band_rows:1<<job.shift;
    for(int y=top;y<bottom;y+=step) {
        const int n=std::min(step,bottom-y);uint16_t *to=job.out+std::size_t(y)*width;
        if(band[ctx]) {
            g.render(ctx,0,int16_t(y),width,int16_t(n),g2::makeSurface(g2::PixelFormat::RGB565,width,step,band[ctx]));
            std::memcpy(to,band[ctx],std::size_t(n)*width*2);
        } else g.render(ctx,0,int16_t(y),width,int16_t(n),g2::makeSurface(g2::PixelFormat::RGB565,width,n,to));
#ifdef SGFX_TEST_PIECE
        SGFX_TEST_PIECE; // the PC test makes the processors as slow as the board's
#endif
        const auto pause=esp_timer_get_time();between();away+=esp_timer_get_time()-pause;
    }
    job.busy[ctx]+=uint32_t(esp_timer_get_time()-begin-away);++job.drawn;
}
void draw_all(int ctx) {for(int s;(s=take_front())>=0;)draw_strip(ctx,s,[]{});}
void helper_task(void *) {
    for(;;) {ulTaskNotifyTake(pdTRUE,portMAX_DELAY);call.work(call.argument);xSemaphoreGive(helper_done);}
}
uint32_t cpu_needed_version=0;bool cpu_needed=false; // the scene holds shapes the FPGA cannot draw
void set_bands(int rows) {
    if(rows==band_rows && (rows==0 || (band[0] && band[1])))return;
    for(auto &b:band) {heap_caps_free(b);b=nullptr;}
    band_rows=rows;
    // The strip buffers of both cores or none: a smaller one if the memory is too broken up.
    while(band_rows) {
        bool ok=true;
        for(auto &b:band) {b=static_cast<uint8_t *>(heap_caps_aligned_alloc(64,std::size_t(band_rows)*width*2,MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));ok=ok && b;}
        if(ok)return;
        for(auto &b:band) {heap_caps_free(b);b=nullptr;}
        band_rows=band_rows>4?band_rows/2:0;
    }
}
bool prepare(const Settings &c) {
    if(!scenes.prepare(external,c.scene))return false;
    for(auto &s:slots)if(!s.arena) {
        void *shots=external(Capture::bytes());s.arena=external(arena_bytes);
        if(!shots || !s.arena) {heap_caps_free(shots);heap_caps_free(s.arena);s.arena=nullptr;return false;}
        s.capture.attach(shots);
        auto config=g3::defaultConfig(width,height,s.arena,arena_bytes);config.renderContexts=2;config.spanCapacity=512;config.primitiveCapacity=primitives;s.g.init(config);
    }
    if(!team.work) {
        void *shots=external(Capture::shot_bytes);team.work=external(slots[0].g.partBytes());
        if(!shots || !team.work) {heap_caps_free(shots);heap_caps_free(team.work);team.work=nullptr;return false;}
        part_capture.attach_part(shots);team.record_bytes=part_records;
        team.start=[](void *,void (*work)(void *),void *argument){run_helper(work,argument);};team.wait=[](void *){wait_helper();};
    }
    if(!helper_done)helper_done=xSemaphoreCreateBinary();
    if(!helper_done)return false;
    // Below strip_link (5): the link is served first, the helper takes what is left.
    if(!helper && xTaskCreatePinnedToCore(helper_task,"sgfx_core1",8192,nullptr,4,&helper,1)!=pdPASS) {helper=nullptr;return false;}
    // 20 KB of internal memory that the link can use better while only the FPGA draws.
    set_bands(c.renderer!=Renderer::Fpga || (cpu_needed && cpu_needed_version==c.version)?c.rows:0);return true;
}

// ---- one picture
double cpu_us=3000,fpga_us=6000; // running averages per strip
// second: the helper has nothing to do and may build along.
void build(Slot &s,const Settings &c,double frame,bool second) {
    if(cpu_needed_version!=c.version) {cpu_needed_version=c.version;cpu_needed=false;}
    s.built=Times{};g3::simdEnabled=c.simd;const auto begin=esp_timer_get_time();
    Team *const with=second && c.build_cores>1?&team:nullptr;
    const bool tap=c.renderer!=Renderer::Cpu;bool library=c.renderer!=Renderer::Fpga || cpu_needed;
    for(;;) {
        s.g.setTriangleTap(tap?Capture::tap:nullptr,&s.capture);
        team.capture=tap?&s.capture:nullptr;team.part_capture=&part_capture;
        s.capture.begin(!library);scenes.build(s.g,c.scene,c.load,frame,with);
        if(tap)s.capture.finish();
        if(library || !s.capture.unsupported())break;
        library=cpu_needed=true;++s.built.rebuilt; // once per scene: from now on both are kept
    }
    s.built.helped=with?team.helped:0;const auto built=esp_timer_get_time();
    if(library)s.g.beginRender();
    s.built.vertex=uint32_t(built-begin);s.built.sort=uint32_t(esp_timer_get_time()-built);
    s.library=library;s.frame=frame;s.version=c.version;s.ready=true;
}
template<class During> bool draw(Slot &s,const Settings &c,uint16_t *out,Times &t,During &&during) {
    const auto begin=esp_timer_get_time();
    const bool link=c.renderer!=Renderer::Cpu;const unsigned refused=link?s.capture.unsupported():Capture::all_strips;
    job.slot=&s;job.out=out;job.shift=link?s.capture.row_shift():strip::shift_now();job.busy[0]=job.busy[1]=0;job.drawn=0;
    int n=0;for(unsigned k=0;k<strip::count_of(job.shift);++k)job.queue[n++]=uint8_t(k);
    if(link)std::sort(job.queue,job.queue+n,[&](uint8_t a,uint8_t b) { // what only the CPU can draw, then light to heavy
        const bool ra=refused>>a&1,rb=refused>>b&1;
        return ra!=rb?ra:s.capture.references(a)!=s.capture.references(b)?s.capture.references(a)<s.capture.references(b):a<b;
    });
    job.low=0;job.high=n;
    t.triangles=link?s.capture.triangles():uint32_t(s.g.getStats().triCount);t.references=link?s.capture.references():0;t.unsupported=unsigned(__builtin_popcount(link?refused:0));
    bool ok=true;const bool two=c.cores>1 && (!link || c.share_helper || refused==Capture::all_strips);
    const auto start_helper=[&]{if(two && s.library) {run_helper([](void *){draw_all(1);},nullptr);return true;}return false;};
    const auto timed=[&](uint32_t &sum,auto &&work){const auto from=esp_timer_get_time();work();sum+=uint32_t(esp_timer_get_time()-from);};
    if(!link || refused==Capture::all_strips) {
        const bool helped=start_helper();timed(t.ahead,[&]{during(!helped);});
        draw_all(0);
        if(helped)timed(t.wait,wait_helper);
    } else {
        const auto before=dock_gpu::strip_stats();const auto color=clear_color(scenes.clear[0],scenes.clear[1],scenes.clear[2]);
        dock_gpu::StripSink sink;ok=job.shift==strip::shift_now() && sink.begin(nullptr,nullptr);
        strip::Writer<dock_gpu::StripSink> writer(sink);unsigned sent=0;
        const auto send=[&] {
            const int k=take_back(refused);if(k<0)return false;
            timed(t.encode,[&]{ok=s.capture.encode(writer,unsigned(k),color,out+(std::size_t(k)<<job.shift)*width) && ok;});++sent;return true;
        };
        const auto waiting=[&] {const int n=int(sent)-int(uint32_t(dock_gpu::strip_stats().replies)-uint32_t(before.replies));return std::max(0,n);};
        if(ok && c.renderer==Renderer::Fpga) {
            while(ok && send()) {}
            const bool helped=start_helper();timed(t.ahead,[&]{during(!helped);});
            if(ok)draw_all(0);
            if(helped)wait_helper();
        } else if(ok) {
            // Keep the link two strips of 32 rows ahead as long as it would be done with one more
            // before the processors are done with all that is left.
            const int depth=3<<(5-job.shift);
            const auto feed=[&] {while(ok && waiting()<depth && (waiting()+1)*fpga_us<left()*cpu_us && send()) {}};
            feed();const bool helped=start_helper();timed(t.ahead,[&]{during(!helped);});
            while(ok && left()) {
                feed();const int rest=left();if(!rest)break;
                portENTER_CRITICAL(&job_lock);const bool forced=job.low<job.high && (refused>>job.queue[job.low]&1);portEXIT_CRITICAL(&job_lock);
                if(forced || cpu_us<(waiting()+rest)*fpga_us) {
                    const int k=take_front();if(k>=0)draw_strip(0,k,feed);
                } else if(waiting()<depth)send();
                else timed(t.wait,[]{vTaskDelay(1);});
            }
            if(helped)wait_helper();
        }
        timed(t.wait,[&]{ok=sink.end() && ok;});
        const auto after=dock_gpu::strip_stats();
        t.fpga_strips=sent;t.lists=uint32_t(after.lists-before.lists);t.list_bytes=uint32_t(after.list_bytes-before.list_bytes);t.link_busy=uint32_t(after.busy_us-before.busy_us);
        // A side that got nothing is slowly believed faster, so that one bad time is not kept for ever.
        if(ok && sent)fpga_us+=(double(t.link_busy)/sent-fpga_us)*.2;
        else if(ok)fpga_us*=.98;
    }
    if(s.library)s.g.endRender();
    s.ready=false;t.cpu_strips=job.drawn;t.core[0]=job.busy[0];t.core[1]=job.busy[1];
    if(t.cpu_strips)cpu_us+=(double(t.core[0]+t.core[1])/t.cpu_strips-cpu_us)*.2;
    else cpu_us*=.98;
    t.draw=uint32_t(esp_timer_get_time()-begin);return ok;
}
// The link belongs to one frame at a time, as in the FPGA backend of the lab demos.
struct Link {
    bool held=false;
    bool take(const Settings &c) {
        if(c.renderer==Renderer::Cpu)return true;
        uint16_t info=0;
        if(!dock_gpu::strip_negotiated() || !dock_gpu::begin_frame())return false;
        held=true;return dock_gpu::command(TRI_INFO,0,&info) && info==0x2020;
    }
    ~Link() {if(held)dock_gpu::end_frame();}
};
void failed(const char *text) {
    char copy[sizeof report.error]{};std::strncpy(copy,text,sizeof copy-1);
    portENTER_CRITICAL(&report_lock);std::memcpy(report.error,copy,sizeof copy);portEXIT_CRITICAL(&report_lock);
}

int which=0;unsigned relink_streak=0;int64_t yielded=0,last_done=0;
struct Clock {uint32_t version=~0u;double base=0;int64_t from=0;} clock_;
double next_frame(const Settings &c,double previous,bool first) {
    if(first)return c.frame;
    if(!c.realtime)return previous+c.step;
    return clock_.base+double(esp_timer_get_time()-clock_.from)*30/1e6;
}
void compare_pictures(const Host &host,Comparison &c) {
    uint16_t *picture[2]={host.buffers[(*host.front+1)%3],host.spare};
    if(!prepare(c.a)) {std::snprintf(c.error,sizeof c.error,"out_of_memory");return;}
    for(int i=0;i<2;++i) {
        Settings s=i?c.b:c.a;s.version=c.a.version*2+unsigned(i)+0x80000000u;Times t;bool ok=false;
        for(int attempt=0;attempt<3 && !ok;++attempt) {
            if(attempt && s.renderer!=Renderer::Cpu && !dock_gpu::armed())dock_gpu::relink();
            build(slots[0],s,s.frame,true);Link link;dock_gpu::set_strip_tolerance(false);
            if(!link.take(s))continue;
            ok=draw(slots[0],s,picture[i],t,[](bool){});
        }
        c.fpga_strips[i]=int(t.fpga_strips);
        if(!ok) {std::snprintf(c.error,sizeof c.error,"%s",dock_gpu::error());slots[0].ready=slots[1].ready=false;return;}
    }
    slots[0].ready=slots[1].ready=false;
    for(int y=0;y<height;++y)for(int x=0;x<width;++x) {
        const unsigned p=picture[0][y*width+x],q=picture[1][y*width+x];if(p==q)continue;
        ++c.different;++c.strips[y>>job.shift];const int last=(1<<job.shift)-1,row=y&last;c.edges+=row==0 || row==last;
        const int dr=std::abs(int(p>>11)-int(q>>11))*8,dg=std::abs(int(p>>5&63)-int(q>>5&63))*4,db=std::abs(int(p&31)-int(q&31))*8;
        c.large+=std::max(dr,std::max(dg,db))>=48;
    }
    c.ok=true;
}
} // namespace

bool wanted() {return comparison.pending || (wish.on && (wish.running || redraw));}
void release() {set_bands(0);}
bool active() {return wish.on || comparison.pending;}
bool by_fpga() {return wish.renderer!=Renderer::Cpu;}
static constexpr struct {SceneId scene;const char *title;} demos[demo_count]={
    {SceneId::City,"SHAPOGFX CITY"},{SceneId::LabRobot,"SHAPOGFX ROBOT"},{SceneId::LabDancer,"SHAPOGFX DANCER"}};
const char *demo_title(int demo) {return demos[demo].title;}
double rate() {
    portENTER_CRITICAL(&report_lock);const auto n=report.frames;const auto t=report.latest-report.since;portEXIT_CRITICAL(&report_lock);
    return n && t>0?n*1e6/double(t):0;
}
void play(int demo,int load,bool fpga,bool running) {
    Settings c;c.on=true;c.running=running;c.scene=demos[demo].scene;c.load=load;c.renderer=fpga?Renderer::Fpga:Renderer::Cpu;c.build_cores=1;
    if(wish.scene==c.scene) {portENTER_CRITICAL(&report_lock);c.frame=report.shown_frame;portEXIT_CRITICAL(&report_lock);}
    c.version=wish.version+1;wish=c;redraw=true;
}
void stop() {if(wish.on) {wish.on=false;++wish.version;}}

void turn(const Host &host) {
    bsp_display_lock(0);
    if(comparison.pending) {
        bsp_display_unlock();
        compare_pictures(host,comparison); // the USB task waits and does not touch it
        bsp_display_lock(0);
        if(comparison.ok)host.show(host.context,(*host.front+1)%3); // the first of the two
        comparison.pending=false;bsp_display_unlock();xSemaphoreGive(compared);return;
    }
    const Settings c=wish;const bool once=!c.running;redraw=false;bsp_display_unlock();
    if(!c.on)return;
    const auto begin=esp_timer_get_time();
    if(!prepare(c)) {failed("out_of_memory");bsp_display_lock(0);if(wish.version==c.version)wish.on=false;bsp_display_unlock();return;}
    const bool first=clock_.version!=c.version;
    if(first) {
        clock_={c.version,c.frame,begin};last_done=0;slots[0].ready=slots[1].ready=false;
        portENTER_CRITICAL(&report_lock);
        const auto relinks=report.relinks;report=Report{};report.relinks=relinks;report.since=begin;report.rows=band_rows;report.band_bytes=uint32_t(band_rows)*width*2*2;report.arena_bytes=2*(arena_bytes+Capture::bytes())+Capture::shot_bytes+slots[0].g.partBytes();
        portEXIT_CRITICAL(&report_lock);
    }
    Slot &now=slots[which],&then=slots[which^1];static double previous=0;
    // Also when another circuit answers since then: its strips have another height.
    if(!now.ready || now.version!=c.version || now.capture.row_shift()!=strip::shift_now())build(now,c,next_frame(c,previous,first),true);
    const double frame=now.frame;Times t=now.built;
    dock_gpu::set_strip_tolerance(!once); // a single picture is meant to be looked at closely
    const int back=(*host.front+1)%3;bool ok;
    {
        Link link;ok=link.take(c);
        const bool ahead=c.overlap && !once;
        if(ok)ok=draw(now,c,host.buffers[back],t,[&](bool idle){if(ahead)build(then,c,next_frame(c,frame,false),idle);});
        else if(now.library)now.g.endRender();
    }
    now.ready=false;
    if(!ok) {
        failed(std::strcmp(dock_gpu::error(),"none")?dock_gpu::error():"fpga_not_ready");
        if(c.renderer!=Renderer::Cpu && dock_gpu::strip_mode() && relink_streak<3) {
            ++relink_streak;
            if(!dock_gpu::armed() && dock_gpu::relink()) {
                portENTER_CRITICAL(&report_lock);++report.relinks;portEXIT_CRITICAL(&report_lock);
                if(once) {bsp_display_lock(0);redraw=true;bsp_display_unlock();}
                vTaskDelay(1);return;
            }
        }
        bsp_display_lock(0);if(wish.version==c.version)wish.on=false;
        host.note(host.context,"ShapoGFX stopped",dock_gpu::error());bsp_display_unlock();return;
    }
    relink_streak=0;previous=frame;if(then.ready)which^=1;
    const auto drawn=esp_timer_get_time();
    bsp_display_lock(0);
    if(wish.version==c.version)host.show(host.context,back);
    const auto done=esp_timer_get_time();
    // Overlapped: the time from one finished picture to the next. Otherwise the plain sum.
    t.show=uint32_t(done-drawn);t.total=uint32_t(last_done?done-last_done:done-begin);last_done=done;
    const auto stats=now.g.getStats();
    portENTER_CRITICAL(&report_lock);
    auto &r=report;r.last=t;r.stats=stats;r.dropped+=uint32_t(stats.triDropped+stats.spanDropped+stats.layersDropped+stats.badIndices+stats.nodesDropped);
    r.shown_frame=frame;r.latest=done;
    if(!first) { // the first picture includes building meshes and textures
        const uint32_t v[11]={t.vertex,t.sort,t.draw,t.encode,t.wait,t.show,t.total,t.ahead,t.core[0],t.core[1],t.link_busy};
        for(int i=0;i<11;++i)r.sum[i]+=v[i];
        ++r.frames;
    } else r.since=done;
    const uint32_t frames=r.frames;const double seconds=double(r.latest-r.since)/1e6;
    portEXIT_CRITICAL(&report_lock);
    if(once || first || frames%32==0) {
        char a[120],b[140];
        std::snprintf(a,sizeof a,"ShapoGFX %s / %s | %.1f FPS",scene_name(c.scene),renderer_names[int(c.renderer)],seconds>0?frames/seconds:0);
        std::snprintf(b,sizeof b,"vertex %.1f  sort %.1f  draw %.1f  show %.1f  frame %.1f ms | %u triangles",t.vertex/1e3,t.sort/1e3,t.draw/1e3,t.show/1e3,t.total/1e3,unsigned(t.triangles));
        host.note(host.context,a,b);
    }
    bsp_display_unlock();
    if(done-yielded>100000) {vTaskDelay(1);yielded=esp_timer_get_time();} // the idle task feeds the watchdog
}

namespace {
bool whole(const cJSON *v,int low,int high) {return cJSON_IsNumber(v) && v->valuedouble>=low && v->valuedouble<=high && v->valuedouble==double(int(v->valuedouble));}
template<class T> bool named(const cJSON *v,const char *const *names,int n,T &out) {
    if(!cJSON_IsString(v))return false;
    for(int i=0;i<n;++i)if(!std::strcmp(v->valuestring,names[i])) {out=T(i);return true;}
    return false;
}
const char *read(const cJSON *q,Settings &c) { // the reason when something is wrong
    static const char *scene_names[scene_total];for(int i=0;i<scene_total;++i)scene_names[i]=scene_name(SceneId(i));
    const auto item=[&](const char *key){return cJSON_GetObjectItemCaseSensitive(q,key);};
    if(const auto *v=item("scene");v && !named(v,scene_names,scene_total,c.scene))return "scene: city, gallery, lab_city, lab_dancer, lab_robot, lab_wind";
    if(const auto *v=item("renderer");v && !named(v,renderer_names,3,c.renderer))return "renderer: cpu, fpga, share";
    if(const auto *v=item("load")) {if(!whole(v,0,load_count-1))return "load: 0..2";c.load=v->valueint;}
    if(const auto *v=item("cores")) {if(!whole(v,1,2))return "cores: 1 or 2";c.cores=v->valueint;}
    if(const auto *v=item("build_cores")) {if(!whole(v,1,2))return "build_cores: 1 or 2";c.build_cores=v->valueint;}
    if(const auto *v=item("rows")) {if(!whole(v,0,32) || (v->valueint&(v->valueint-1)) || (v->valueint && v->valueint<4))return "rows: 0 (straight to PSRAM), 4, 8, 16, 32";c.rows=v->valueint;}
    if(const auto *v=item("frame")) {if(!cJSON_IsNumber(v) || !(v->valuedouble>=0 && v->valuedouble<=1e6))return "frame: 0..1000000";c.frame=v->valuedouble;}
    if(const auto *v=item("step")) {if(!cJSON_IsNumber(v) || !(v->valuedouble>=0 && v->valuedouble<=100))return "step: 0..100";c.step=v->valuedouble;}
    const struct {const char *key;bool &value;} flags[]={{"running",c.running},{"realtime",c.realtime},{"overlap",c.overlap},{"simd",c.simd},{"share_helper",c.share_helper}};
    for(const auto &f:flags)if(const auto *v=item(f.key)) {if(!cJSON_IsBool(v))return "running, realtime, overlap, simd, share_helper: true or false";f.value=cJSON_IsTrue(v);}
    return nullptr;
}
cJSON *status() {auto *d=cJSON_CreateObject();add_status(d);return usb_api::success(d);}
}
void add_status(cJSON *data) {
    auto *d=cJSON_AddObjectToObject(data,"sgfx");const Settings c=wish;
    portENTER_CRITICAL(&report_lock);const Report r=report;portEXIT_CRITICAL(&report_lock);
    const auto number=[](cJSON *o,const char *k,double v){cJSON_AddNumberToObject(o,k,v);};
    cJSON_AddBoolToObject(d,"active",c.on);cJSON_AddBoolToObject(d,"running",c.running);
    cJSON_AddStringToObject(d,"scene",scene_name(c.scene));cJSON_AddStringToObject(d,"renderer",renderer_names[int(c.renderer)]);
    number(d,"load",c.load);number(d,"cores",c.cores);number(d,"build_cores",c.build_cores);number(d,"helped_jobs",r.last.helped);number(d,"rows",r.rows);cJSON_AddBoolToObject(d,"overlap",c.overlap);
    cJSON_AddBoolToObject(d,"realtime",c.realtime);cJSON_AddBoolToObject(d,"simd",c.simd && simd_built);cJSON_AddBoolToObject(d,"share_helper",c.share_helper);
    number(d,"frame",r.shown_frame);number(d,"frames",r.frames);
    const double seconds=double(r.latest-r.since)/1e6;number(d,"fps",r.frames && seconds>0?r.frames/seconds:0);
    const auto &t=r.last;auto *l=cJSON_AddObjectToObject(d,"last"),*m=cJSON_AddObjectToObject(d,"mean");
    static constexpr const char *keys[11]={"vertex_us","sort_us","draw_us","encode_us","wait_us","show_us","total_us","built_ahead_us","core0_us","core1_us","link_us"};
    const uint32_t v[11]={t.vertex,t.sort,t.draw,t.encode,t.wait,t.show,t.total,t.ahead,t.core[0],t.core[1],t.link_busy};
    for(int i=0;i<11;++i) {number(l,keys[i],v[i]);number(m,keys[i],r.frames?std::round(r.sum[i]/r.frames):0);}
    number(d,"triangles",t.triangles);number(d,"references",t.references);number(d,"fpga_strips",t.fpga_strips);number(d,"cpu_strips",t.cpu_strips);
    number(d,"unsupported_strips",t.unsupported);number(d,"lists",t.lists);number(d,"list_bytes",t.list_bytes);
    number(d,"dropped",r.dropped);number(d,"span_peak",r.stats.spanPeak);number(d,"arena_used",double(r.stats.arenaUsed));number(d,"arena_size",double(r.stats.arenaSize));
    number(d,"internal_band_bytes",r.band_bytes);number(d,"psram_bytes",r.arena_bytes);number(d,"relinks",r.relinks);
    number(d,"free_internal",double(heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT)));number(d,"largest_internal",double(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT)));
    number(d,"helper_stack_free",helper?double(uxTaskGetStackHighWaterMark(helper)):0);
    cJSON_AddStringToObject(d,"error",r.error);
}
cJSON *command(const cJSON *q) {
    const auto *a=cJSON_GetObjectItemCaseSensitive(q,"action");const char *action=cJSON_IsString(a)?a->valuestring:"status";
    if(!std::strcmp(action,"status"))return status();
    if(!std::strcmp(action,"stop")) {stop();return status();}
    Settings c=wish;
    if(!std::strcmp(action,"start") || !std::strcmp(action,"set")) {
        if(!std::strcmp(action,"set") && !wish.on)return usb_api::error("not_active","sgfx start first");
        c.frame=0;if(const char *wrong=read(q,c))return usb_api::error("invalid_argument",wrong);
        if(c.renderer!=Renderer::Cpu && !dock_gpu::strip_negotiated())return usb_api::error("unavailable","fpga and share need link arm with strips");
        c.on=true;c.version=wish.version+1;wish=c;redraw=true;return status();
    }
    if(!std::strcmp(action,"compare")) {
        if(const char *wrong=read(q,c))return usb_api::error("invalid_argument",wrong);
        Settings other=c;c.renderer=Renderer::Cpu;other.renderer=Renderer::Fpga;
        const auto *x=cJSON_GetObjectItemCaseSensitive(q,"a"),*y=cJSON_GetObjectItemCaseSensitive(q,"b");
        if((x && !named(x,renderer_names,3,c.renderer)) || (y && !named(y,renderer_names,3,other.renderer)))return usb_api::error("invalid_argument","a, b: cpu, fpga, share");
        // The second picture can also be drawn without the SIMD unit, to check that unit.
        if(const auto *s=cJSON_GetObjectItemCaseSensitive(q,"b_simd");s)other.simd=cJSON_IsTrue(s);
        // Or built by another number of cores.
        if(const auto *s=cJSON_GetObjectItemCaseSensitive(q,"b_build_cores");s) {if(!whole(s,1,2))return usb_api::error("invalid_argument","b_build_cores: 1 or 2");other.build_cores=s->valueint;}
        if((c.renderer!=Renderer::Cpu || other.renderer!=Renderer::Cpu) && !dock_gpu::strip_negotiated())return usb_api::error("unavailable","fpga and share need link arm with strips");
        if(comparison.pending)return usb_api::error("busy","comparison running");
        if(!compared)compared=xSemaphoreCreateBinary();
        if(!compared)return usb_api::error("no_memory","semaphore");
        xSemaphoreTake(compared,0);comparison=Comparison{};comparison.a=c;comparison.b=other;comparison.pending=true;
        bsp_display_unlock();const bool answered=xSemaphoreTake(compared,pdMS_TO_TICKS(20000))==pdTRUE;bsp_display_lock(0);
        if(!answered)return usb_api::error("timeout","The main loop did not answer in 20 s");
        const auto &r=comparison;if(!r.ok)return usb_api::error("compare_failed",r.error);
        auto *d=cJSON_CreateObject();cJSON_AddStringToObject(d,"scene",scene_name(c.scene));cJSON_AddNumberToObject(d,"load",c.load);cJSON_AddNumberToObject(d,"frame",c.frame);
        cJSON_AddStringToObject(d,"a",renderer_names[int(c.renderer)]);cJSON_AddStringToObject(d,"b",renderer_names[int(other.renderer)]);
        cJSON_AddNumberToObject(d,"pixels",width*height);cJSON_AddNumberToObject(d,"different",r.different);cJSON_AddNumberToObject(d,"percent",100.0*r.different/(width*height));
        cJSON_AddNumberToObject(d,"large",r.large);cJSON_AddNumberToObject(d,"on_strip_edges",r.edges);
        cJSON_AddNumberToObject(d,"a_fpga_strips",r.fpga_strips[0]);cJSON_AddNumberToObject(d,"b_fpga_strips",r.fpga_strips[1]);
        auto *s=cJSON_AddArrayToObject(d,"strips");for(const auto n:r.strips)cJSON_AddItemToArray(s,cJSON_CreateNumber(n));
        return usb_api::success(d);
    }
    return usb_api::error("invalid_argument","sgfx actions: start, set, stop, status, compare");
}
}
