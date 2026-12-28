#include "esp_attr.h"
#include "sdkconfig.h"
#include "lab.hpp"
#include "dock_gpu.hpp"
#include "driver/parlio_rx.h"
#include "dock_dma_rx.hpp"
#include "raster2d_protocol.h"
#include "scene_geometry.hpp"
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
#include "dock_dma_tx.hpp"
#include "driver/parlio_tx.h"
#endif
#include "session.hpp"
#include "menu.hpp"
#include "lineup.hpp"
#include "link_profile.hpp"
#include "ready_sleep.hpp"
#include "two_cores.hpp"
#include "link_rate.hpp"
#include "shown_rate.hpp"
#include "last_reset.hpp"
#include "cpu_overlay.hpp"
#include "link_profile_steps.hpp"
#include "esp_rom_sys.h"
#include "strip_list.hpp"
#include "polygon_live_clock.hpp"
#include "picture_out.hpp"
#include "sgfx_hooks.hpp"
#include "fractal_live_policy.hpp"
#include "fractal_zoom.hpp"
#include "fractal_deep.hpp"
#include "fractal_sampling.hpp"
#include "usb_api.hpp"
#include "esp_app_desc.h"
#include "esp_chip_info.h"
#include "esp_random.h"
#include "mbedtls/base64.h"
#include "bsp/esp-bsp.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>

namespace {
char relink_cause[400]="none"; // the error before the last new handshake of a live demo / the last stage of the receiver
TaskHandle_t render_task_handle=nullptr;
#ifdef CONFIG_GPU_LAB_QUALIFIED_DEMO
constexpr bool qualified_demo_profile=true;
#else
constexpr bool qualified_demo_profile=false;
#endif
using namespace lab;
constexpr uint32_t cyan=0x42E8E0, violet=0xAD91FF, muted=0x8B9AB5, orange=0xFFB454;
Cpu cpu;
CpuInteger cpu_integer;
Fpga fpga;
Configuration configuration=[] {
    Configuration c;
#ifdef CONFIG_GPU_LAB_VISUAL_PROFILE
    c.request.scene=Scene::Polygon;
    c.request.load=0;
    c.mode=Mode::CPU;
    c.raster=Raster::IntegerG0;
#endif
    return c;
}();
Raster &raster=configuration.raster;
Backend &backend_for(Mode m, Raster r) {
    if(m==Mode::FPGA) return fpga;
    return r==Raster::Legacy?static_cast<Backend &>(cpu):static_cast<Backend &>(cpu_integer);
}
bool available(Mode m, Raster r, Scene scene);
bool usable(Mode m,Raster r,const Request &q) {return available(m,r,q.scene) && !(q.scene==Scene::Polygon && q.polygon_demo!=PolygonDemo::Cubes && model_scene_enabled());}
bool available(Mode m, Raster r, Scene scene) { return (m!=Mode::FPGA || r==Raster::IntegerG0) && backend_for(m,r).available(scene); }
// Not in internal memory: that is for what the link and its DMA use.
EXT_RAM_BSS_ATTR Result results[2][2][scene_count][load_count];
EXT_RAM_BSS_ATTR Result polygon_results[2][2][4][load_count];
uint32_t polygon_result_runs[2][2][4][load_count]{};
Result &result_for(int flavor,int backend,int scene,int load,PolygonDemo demo) {
    return scene==int(Scene::Polygon)&&demo!=PolygonDemo::Cubes?polygon_results[flavor][backend][int(demo)][load]:results[flavor][backend][scene][load];
}
Request &request=configuration.request;
Mode &mode=configuration.mode;
bool &running=configuration.running;
bool measuring=false, suite=false, suite_lineup=false; // lineup: BENCHMARK ALL, not the PC suite
unsigned fractal_live_scale=2; // half the width and height: twice the pictures
// LIVE Mandelbrot on the CPU by perturbation. The FPGA core has no such mode: it keeps the usual zoom.
bool fractal_deep=false;
DeepZoom deep_zoom;
std::atomic<bool> deep_computing{false};
bool start_deep_zoom() {
    if(deep_zoom.started())return true;
    void *storage=heap_caps_malloc(DeepZoom::storage_bytes,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    if(!storage)return false;
    deep_zoom.start(storage);
    const auto compute=[](void *) {
        for(int64_t rested=esp_timer_get_time();;) {
            if(!deep_computing.load() || !deep_zoom.compute_row()) {vTaskDelay(pdMS_TO_TICKS(10));rested=esp_timer_get_time();}
            else if(esp_timer_get_time()-rested>100000) {vTaskDelay(1);rested=esp_timer_get_time();} // idle task, watchdog
        }
    };
    // The other core than the one that shows the pictures, below LVGL.
    if(xTaskCreatePinnedToCore(compute,"deep_zoom",4096,nullptr,1,nullptr,1-xPortGetCoreID())==pdPASS)return true;
    std::printf("GPU LAB: no task for the deep zoom\n");abort();
}
bool step_requested=false,render_active=false;
const char *last_step_error="none";
uint32_t completed_frames=0;
// Live pictures use the fast CPU drawer, measurements and single pictures the reference (Auto).
enum class CpuDrawer {Auto,Fast,Reference} cpu_drawer=CpuDrawer::Auto;
std::atomic<uint32_t> generation{0};
std::atomic<bool> diagnostic_active{false};
uint32_t run_frame=0;
Samples samples;
ShownRate shown_rate;float live_fps[2][2][lineup_count][load_count]={}; // [raster][mode], 0: not run yet
LinkTotal run_link;EXT_RAM_BSS_ATTR LinkTotal link_results[lineup_count][load_count]; // of BENCHMARK, FPGA only
struct MenuButton {lv_obj_t *box,*caption,*value;} menu_buttons[menu_keys];
lv_obj_t *setup_panel, *setup_raster, *setup_link;
bool link_wanted=false,linking=false; // the renderer makes the connection, so nothing is being drawn then
bool stopped_by_failure=false,link_only=false;
constexpr int setup_raster_key=menu_keys,setup_link_key=menu_keys+1,setup_effects_key=menu_keys+2;
uint8_t live_effects=Request::shadows|Request::moving_light;bool still_effects=false; // stills: for comparing pictures
// Trial: translucent and textured sprites laid over the picture by the CPU (cpu_overlay.hpp).
struct Overlay {
    cpu_overlay::Kind kind=cpu_overlay::Kind::None;unsigned sprites=4;bool early=true; // early: strip by strip while the link works
    bool gpu=false;unsigned cpu_strips=0;bool heavy=false; // gpu: the FPGA draws the flat ones. cpu_strips: strips that the CPU draws
    cpu_overlay::Texel *texture=nullptr;uint32_t us=0;bool was_early=false,was_gpu=false;
} overlay;
cpu_overlay::Picture overlay_picture;
void overlay_begin(const Request &r,bool strips,const uint16_t *base) { // while no strip is on its way
    const bool on=overlay.kind!=cpu_overlay::Kind::None && !measuring && r.scene==Scene::Polygon;
    overlay_picture.place(on?overlay.kind:cpu_overlay::Kind::None,overlay.sprites,r.frame,overlay.texture);
    overlay.was_early=on && strips && overlay.early;
    cpu_overlay::early.base=base;cpu_overlay::early.picture=overlay.was_early?&overlay_picture:nullptr;
    namespace strip=lab::strip;
    overlay.was_gpu=overlay.was_early && overlay.gpu && dock_gpu::strip_blend();
    strip::front.count=0;strip::front.blend=strip::alpha_blend(cpu_overlay::flat_weight);
    cpu_overlay::early.first=overlay.was_gpu?overlay_picture.flats:0;
    for(unsigned i=0;i<cpu_overlay::early.first;++i) { // two triangles, nearer than anything else
        const auto &s=overlay_picture.sprites[i];const int x0=s.x*16,y0=s.y*16,x1=x0+cpu_overlay::sprite_width*16,y1=y0+cpu_overlay::sprite_height*16;
        for(int k=0;k<2;++k) {
            auto &t=strip::front.t[strip::front.count++];
            t.x[0]=x0;t.y[0]=y0;t.x[1]=x1;t.y[1]=k?y1:y0;t.x[2]=k?x0:x1;t.y[2]=y1;
            for(auto &z:t.z)z=65535;
            t.color=s.colour;
        }
    }
    const bool split=strips && !measuring && r.scene==Scene::Polygon && (!on || overlay.early);
    strip::left_out.wanted=split?overlay.cpu_strips:0;strip::left_out.heavy=overlay.heavy;
}
void overlay_end(uint16_t *base) { // the picture below is complete
    const bool late=overlay_picture.kind!=cpu_overlay::Kind::None && !overlay.was_early;
    cpu_overlay::early.picture=nullptr;overlay.us=0;
    if(!late)return;
    const auto begin=esp_timer_get_time();
    struct Laying {uint16_t *base;std::atomic<int> row{0};} laying{base};
    two_cores::run([](void *c,int) {
        auto &l=*static_cast<Laying *>(c);constexpr int rows=8;
        for(int y;(y=l.row.fetch_add(rows))<height;)overlay_picture.rows(l.base+y*width,y,std::min(rows,height-y));
    },&laying);
    overlay.us=uint32_t(esp_timer_get_time()-begin);
}
lv_obj_t *setup_effects;
lv_obj_t *image, *status, *metrics, *work_label, *scene_label, *load_label, *mode_label;
lv_obj_t *drawer_badge, *drawer_label;
lv_obj_t *summary, *polygon_demo_selector, *polygon_demo_caption;
lv_obj_t *fractal_scale_selector, *fractal_scale_caption;
lv_obj_t *cpu_bars[lineup_count], *gpu_bars[lineup_count], *row_values[lineup_count];
lv_image_dsc_t descriptors[3]{},live_picture{};
uint16_t *buffers[3], *depth;
uint32_t boot_id, run_id=0, result_runs[2][2][scene_count][load_count]{};
int front=-1;
Request front_request;
// Pictures that showed another pose than the one before: FPS counts also those that did not.
uint32_t moved_frames=0;PolygonLiveClock::Pose last_pose{};
Mode front_mode=Mode::CPU;
Raster front_raster=Raster::Legacy;
std::optional<Mode> shown_drawer;
double live_render_ms=0,live_pipeline_ms=0;
Work live_work;

lv_obj_t *label(lv_obj_t *parent, const char *text, int x, int y, uint32_t color=0xEAF0FF) {
    auto *o=lv_label_create(parent); lv_label_set_text(o,text); lv_obj_set_pos(o,x,y);
    lv_obj_set_style_text_color(o,lv_color_hex(color),0); return o;
}
lv_obj_t *panel(lv_obj_t *parent,int x,int y,int w,int h) {
    auto *o=lv_obj_create(parent); lv_obj_set_pos(o,x,y); lv_obj_set_size(o,w,h);
    lv_obj_set_style_bg_color(o,lv_color_hex(0x101B30),0);
    lv_obj_set_style_border_color(o,lv_color_hex(0x24334B),0);
    lv_obj_set_style_radius(o,16,0); lv_obj_set_style_pad_all(o,12,0);
    lv_obj_remove_flag(o,LV_OBJ_FLAG_SCROLLABLE); return o;
}
void say(const char *text,bool warning=false) {
    static bool orange_now=false;lv_label_set_text(status,text);
    if(orange_now!=warning) {orange_now=warning;lv_obj_set_style_text_color(status,lv_color_hex(warning?orange:cyan),0);}
}
// Which backend drew the picture on the screen, not which one is selected: the two differ while a
// switch is pending and after a failed transfer. True when the badge changed.
bool show_drawer(Mode drawn) {
    if(shown_drawer==drawn) return false;
    shown_drawer=drawn;
    lv_label_set_text(drawer_label,drawer_text(shown_drawer));
    lv_obj_set_style_text_color(drawer_label,lv_color_hex(0x070D1B),0);
    lv_obj_set_style_bg_color(drawer_badge,lv_color_hex(drawn==Mode::CPU?cyan:violet),0);
    return true;
}
void cancel() { measuring=false; suite=false; step_requested=false; link_wanted=link_only=stopped_by_failure=false; ++generation; sgfx::stop(); }
// ShapoGFX demos follow those of the lab on the SCENE button (sgfx_hooks.hpp). 0: a lab demo.
int sgfx_slot=0;
double sgfx_fps[2][sgfx::demo_count+1][load_count]{};
void play_sgfx() {if(sgfx_slot && !measuring && !link_wanted)sgfx::play(sgfx_slot-1,request.load,mode==Mode::FPGA,running);}
// The live flow is solved one picture ahead while the link works. A pause continues from the
// solved state, because going back means starting the wind again.
std::atomic<uint32_t> live_flow_frame{0};
void continue_flow() {if(request.scene==Scene::Flow && request.frame<live_flow_frame)request.frame=live_flow_frame;}
bool begin_measurement(bool all,bool demos=false) {
    if(all) { if(!(demos?start_lineup(configuration,usable):start_suite(configuration,available))) return false; }
    else if(!available(mode,raster,request.scene)) return false;
    sgfx_slot=0;cancel(); running=true; measuring=true; suite=all; suite_lineup=all && demos; ++run_id;
    request.frame=0; request.fractal_scale=1;request.fractal_live_motion=false; run_frame=0; samples.clear(); run_link={};
    return true;
}
void refresh_menu();
void refresh_chart() {
    refresh_menu();
    // LIVE when it has run, else the last BENCHMARK (marked *).
    struct Rate {double fps=0;bool bench=false;};
    const auto rate=[](int demo,int m) {
        Rate r;r.fps=live_fps[int(raster)][m][demo][request.load];if(r.fps>0)return r;
        const auto &b=result_for(int(raster),m,int(lineup[demo].scene),request.load,lineup[demo].polygon);
        if(b.valid) {r.fps=b.fps;r.bench=true;}
        return r;
    };
    double maximum=1;
    for(int s=0;s<lineup_count;++s) for(int m=0;m<2;++m) maximum=std::max(maximum,rate(s,m).fps);
    for(int s=0;s<lineup_count;++s) {
        const auto a=rate(s,0),b=rate(s,1);
        lv_bar_set_value(cpu_bars[s],int(a.fps/maximum*1000),LV_ANIM_OFF);
        lv_bar_set_value(gpu_bars[s],int(b.fps/maximum*1000),LV_ANIM_OFF);
        char text[100],cpu[16]="--",gpu[16]="--";
        if(a.fps>0)fps_text(a.fps,cpu,sizeof cpu);
        if(b.fps>0)fps_text(b.fps,gpu,sizeof gpu);
        const int used=std::snprintf(text,sizeof text,"CPU %s%s / FPGA %s%s FPS",cpu,a.bench?"*":"",gpu,b.bench?"*":"");
        if(a.fps>0 && b.fps>0)std::snprintf(text+used,sizeof text-size_t(used)," | %.1fx",b.fps/a.fps);
        lv_label_set_text(row_values[s],text);
    }
    const bool polygon=request.scene==Scene::Polygon;
    if(polygon) {lv_obj_remove_flag(polygon_demo_selector,LV_OBJ_FLAG_HIDDEN);lv_obj_remove_flag(polygon_demo_caption,LV_OBJ_FLAG_HIDDEN);}
    else {lv_obj_add_flag(polygon_demo_selector,LV_OBJ_FLAG_HIDDEN);lv_obj_add_flag(polygon_demo_caption,LV_OBJ_FLAG_HIDDEN);}
    lv_dropdown_set_selected(polygon_demo_selector,unsigned(request.polygon_demo));
    const bool fractal=request.scene==Scene::Mandelbrot || request.scene==Scene::Julia;
    if(fractal) {lv_obj_remove_flag(fractal_scale_selector,LV_OBJ_FLAG_HIDDEN);lv_obj_remove_flag(fractal_scale_caption,LV_OBJ_FLAG_HIDDEN);}
    else {lv_obj_add_flag(fractal_scale_selector,LV_OBJ_FLAG_HIDDEN);lv_obj_add_flag(fractal_scale_caption,LV_OBJ_FLAG_HIDDEN);}
    lv_dropdown_set_selected(fractal_scale_selector,fractal_deep?3:fractal_live_scale==1?0:fractal_live_scale==2?1:2);
    lv_label_set_text(scene_label,title(request));
    lv_label_set_text(load_label,load_name(request.load));
    lv_label_set_text(mode_label,mode==Mode::CPU?(raster==Raster::Legacy?"setting: CPU / FLOAT":"setting: CPU / INTEGER G0"):"setting: FPGA");
    const auto &r=result_for(int(raster),int(mode),int(request.scene),request.load,request.polygon_demo);
    char text[320],rate_text[16];
    if(r.valid) std::snprintf(text,sizeof text,"BENCH FULL: %s FPS (render mean %.2f ms / p95 %.2f ms / pipeline %.2f ms)",fps_text(r.fps,rate_text,sizeof rate_text),r.render_ms,r.p95_ms,r.pipeline_ms);
    else std::snprintf(text,sizeof text,"BENCH FULL: no completed measurement for this scene / load / mode / raster");
    if(const int demo=lineup_index(request);r.valid && mode==Mode::FPGA && demo>=0) {
        const size_t used=std::strlen(text);if(!link_results[demo][request.load].text(text+used,sizeof text-used,"\nBENCH link: "))text[used]=0;
    }
    if(sgfx_slot) {
        lv_obj_add_flag(polygon_demo_selector,LV_OBJ_FLAG_HIDDEN);lv_obj_add_flag(polygon_demo_caption,LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(fractal_scale_selector,LV_OBJ_FLAG_HIDDEN);lv_obj_add_flag(fractal_scale_caption,LV_OBJ_FLAG_HIDDEN);
        lv_label_set_text(scene_label,sgfx::demo_title(sgfx_slot-1));
        const double c=sgfx_fps[0][sgfx_slot][request.load],f=sgfx_fps[1][sgfx_slot][request.load];char cpu[16]="--",gpu[16]="--";
        if(c>0)fps_text(c,cpu,sizeof cpu);
        if(f>0)fps_text(f,gpu,sizeof gpu);
        const int used=std::snprintf(text,sizeof text,"LIVE of this ShapoGFX demo and load: CPU %s / FPGA %s FPS",cpu,gpu);
        if(c>0 && f>0)std::snprintf(text+used,sizeof text-size_t(used)," | %.1fx",f/c);
    }
    lv_label_set_text(summary,text);
}
MenuState menu_state() {
    MenuState s;s.configuration=configuration;s.measuring=measuring;s.suite=suite;s.linking=linking || link_wanted;
    s.setup_open=!lv_obj_has_flag(setup_panel,LV_OBJ_FLAG_HIDDEN);return s;
}
void refresh_menu() {
    auto items=menu(menu_state());
    if(sgfx_slot)items[size_t(MenuKey::Scene)].value=sgfx::demo_title(sgfx_slot-1);
    for(int i=0;i<menu_keys;++i) {
        const auto &b=menu_buttons[i];const auto &item=items[size_t(i)];
        if(std::strcmp(lv_label_get_text(b.caption),item.caption))lv_label_set_text(b.caption,item.caption);
        if(std::strcmp(lv_label_get_text(b.value),item.value))lv_label_set_text(b.value,item.value);
        lv_obj_set_style_bg_color(b.box,lv_color_hex(item.bright?0x235B70:0x131C2E),0);
        lv_obj_set_style_text_color(b.caption,lv_color_hex(item.bright?0xB9D3DE:0x4A5870),0);
        lv_obj_set_style_text_color(b.value,lv_color_hex(item.bright?0xFFFFFF:0x4A5870),0);
    }
    lv_label_set_text(setup_raster,raster==Raster::Legacy?"RASTER: FLOAT":"RASTER: INTEGER G0");
    lv_label_set_text(setup_effects,live_effects&Request::shadows?"EFFECTS: ON":"EFFECTS: OFF");
    lv_label_set_text(setup_link,dock_gpu::armed()?"LINK: CONNECTED":"LINK: OFF");
}
// FPGA: the renderer connects first if needed (connect_and_switch). CPU: at once.
void switch_drawer() {
    const bool resume=stopped_by_failure;
    if(mode==Mode::FPGA) {
        cancel();mode=Mode::CPU;request.frame=0;say("Drawing with the CPU");
    } else {cancel();link_wanted=true;say("Connecting to the FPGA...");}
    if(resume)running=true;
}
void action(lv_event_t *e) {
    const auto id=reinterpret_cast<intptr_t>(lv_event_get_user_data(e));
    if(id<menu_keys) {
        const auto item=menu(menu_state())[size_t(id)];
        if(!item.bright) {say(item.why,true);return;}
        switch(MenuKey(id)) {
            case MenuKey::Scene:
                if(sgfx_slot?sgfx_slot<sgfx::demo_count:sgfx::demo_count && lineup_index(request)==lineup_count-1) {++sgfx_slot;cancel();break;}
                sgfx_slot=0;
                if(!next_demo(configuration,usable)) {say("No available scene",true);return;}
                cancel();break;
            case MenuKey::Load:cancel();request.load=(request.load+1)%load_count;request.frame=0;break;
            case MenuKey::Drawer:switch_drawer();break;
            case MenuKey::Play:
                if(measuring) {cancel();running=true;request.frame=0;say("Benchmark stopped / LIVE");break;}
                cancel();running=!running;continue_flow();
                // After a failure the link is closed: play connects again.
                if(running && mode==Mode::FPGA && !dock_gpu::armed()) {link_wanted=true;say("Connecting to the FPGA...");}
                else say(running?"LIVE / uncapped":"PAUSED");
                break;
            case MenuKey::BenchThis:case MenuKey::BenchAll:
                if(sgfx_slot && MenuKey(id)==MenuKey::BenchThis) {say("ShapoGFX demos show their LIVE rate only",true);return;}
                if(!begin_measurement(MenuKey(id)==MenuKey::BenchAll,true))say("Nothing to measure here: is the FPGA connected?",true);
                break;
            case MenuKey::Setup:
                if(lv_obj_has_flag(setup_panel,LV_OBJ_FLAG_HIDDEN))lv_obj_remove_flag(setup_panel,LV_OBJ_FLAG_HIDDEN);
                else lv_obj_add_flag(setup_panel,LV_OBJ_FLAG_HIDDEN);
                break;
        }
    } else if(linking || link_wanted || measuring) {say("Busy: wait or stop the benchmark first",true);return;}
    else if(id==setup_effects_key) {
        live_effects=live_effects&Request::shadows?0:Request::shadows|Request::moving_light;
        say(live_effects?"Shadows and moving light on / dancer and robot, LIVE":"Shadows and moving light off");refresh_menu();return;
    }
    else if(id==setup_raster_key) {
        const Raster candidate=raster==Raster::Legacy?Raster::IntegerG0:Raster::Legacy;
        if(!available(mode,candidate,request.scene)) {say("The FPGA draws INTEGER G0 only",true);return;}
        cancel();raster=candidate;request.frame=0;
    } else {
        if(running || render_active || sgfx::active() || diagnostic_active.load()) {say("Press PLAYING to pause first, then change the link",true);return;}
        if(dock_gpu::armed()) {dock_gpu::disarm();say("Link closed");}
        else {link_wanted=true;link_only=true;say("Connecting to the FPGA...");}
    }
    play_sgfx();refresh_chart();
}
void select_polygon_demo(lv_event_t *e) {
    SelectionPatch patch;patch.polygon_demo=PolygonDemo(lv_dropdown_get_selected(lv_event_get_target_obj(e)));
    if(*patch.polygon_demo!=PolygonDemo::Cubes&&model_scene_enabled()){say("Disable resident model before selecting a demo");refresh_chart();return;}
    if(configure(configuration,patch,available)!=SelectionError::None){say("Polygon demo unavailable");refresh_chart();return;}
    cancel();refresh_chart();
}
void select_fractal_live_scale(lv_event_t *e) {
    const unsigned at=lv_dropdown_get_selected(lv_event_get_target_obj(e));
    if(at>3) {refresh_chart();return;}
    fractal_deep=at==3;if(!fractal_deep)fractal_live_scale=1u<<at;cancel();request.frame=0;request.fractal_scale=1;request.fractal_live_motion=false;
    say(fractal_deep?"DEEP: Mandelbrot LIVE on the CPU only / the FPGA keeps the usual zoom":running?"LIVE quality changed / 30 pose ticks per second":"PAUSED / LIVE quality selected");
    refresh_chart();
}
lv_obj_t *press_box(lv_obj_t *parent,int x,int y,int w,int h,int id) {
    auto *o=lv_button_create(parent);lv_obj_set_pos(o,x,y);lv_obj_set_size(o,w,h);lv_obj_set_style_pad_all(o,0,0);
    lv_obj_set_style_bg_color(o,lv_color_hex(0x235B70),0);lv_obj_set_style_shadow_width(o,0,0);
    lv_obj_add_event_cb(o,action,LV_EVENT_CLICKED,reinterpret_cast<void *>(intptr_t(id)));return o;
}
void menu_button(MenuKey key,int x,int w) {
    auto &b=menu_buttons[int(key)];b.box=press_box(lv_screen_active(),x,616,w,62,int(key));
    b.caption=lv_label_create(b.box);lv_label_set_text(b.caption,"");lv_obj_align(b.caption,LV_ALIGN_TOP_MID,0,6);
    b.value=lv_label_create(b.box);lv_label_set_text(b.value,"");lv_obj_set_style_text_font(b.value,&lv_font_montserrat_24,0);
    lv_obj_align(b.value,LV_ALIGN_BOTTOM_MID,0,-5);
}
lv_obj_t *setup_button(int y,int id) {
    auto *l=lv_label_create(press_box(setup_panel,0,y,306,62,id));lv_label_set_text(l,"");lv_obj_center(l);return l;
}
lv_obj_t *bar(lv_obj_t *parent,int y,uint32_t color) {
    auto *o=lv_bar_create(parent); lv_obj_set_pos(o,0,y); lv_obj_set_size(o,286,7);
    lv_bar_set_range(o,0,1000); lv_obj_set_style_bg_color(o,lv_color_hex(0x24334B),LV_PART_MAIN);
    lv_obj_set_style_bg_color(o,lv_color_hex(color),LV_PART_INDICATOR); return o;
}
void create_ui() {
    auto *screen=lv_screen_active(); lv_obj_set_style_bg_color(screen,lv_color_hex(0x070D1B),0);
    lv_obj_remove_flag(screen,LV_OBJ_FLAG_SCROLLABLE);
    auto *title=label(screen,"TAB5 / GPU LAB",24,16); lv_obj_set_style_text_font(title,&lv_font_montserrat_24,0);
    char dimensions[120];std::snprintf(dimensions,sizeof dimensions,"RGB565 %d x %d / shared CPU-GPU resolution / FRACTAL %s",width,height,fractal_palette_name());
    label(screen,dimensions,24,48,muted);
    drawer_badge=panel(screen,922,6,334,52);lv_obj_set_style_pad_all(drawer_badge,0,0);
    drawer_label=label(drawer_badge,drawer_text(std::nullopt),0,0);
#if LV_FONT_MONTSERRAT_36
    lv_obj_set_style_text_font(drawer_label,&lv_font_montserrat_36,0);
#else
    lv_obj_set_style_text_font(drawer_label,&lv_font_montserrat_24,0);
#endif
    lv_obj_center(drawer_label);
    mode_label=label(screen,"",934,62,muted);
    auto *viewport=panel(screen,24,82,880,390);
    image=lv_image_create(viewport); lv_obj_center(image);
    lv_image_set_scale(image,std::min(256*800/width,256*360/height));
    lv_image_set_antialias(image,false); // Equal nearest-neighbour presentation for both backends.
    auto *info=panel(screen,24,484,880,128);
    scene_label=label(info,name(request.scene),4,0,cyan);
    load_label=label(info,"LIGHT",710,0,violet);
    polygon_demo_caption=label(info,"DEMO",285,3,muted);
    polygon_demo_selector=lv_dropdown_create(info);lv_obj_set_pos(polygon_demo_selector,345,-5);lv_obj_set_size(polygon_demo_selector,205,32);
    lv_dropdown_set_options(polygon_demo_selector,"Cubes\nDancer\nRobot\nCity");
    lv_obj_add_event_cb(polygon_demo_selector,select_polygon_demo,LV_EVENT_VALUE_CHANGED,nullptr);
    fractal_scale_caption=label(info,"LIVE QUALITY",285,3,muted);
    fractal_scale_selector=lv_dropdown_create(info);lv_obj_set_pos(fractal_scale_selector,425,-5);lv_obj_set_size(fractal_scale_selector,215,32);
    char quality_options[120];std::snprintf(quality_options,sizeof quality_options,"Full %dx%d\nBalanced %dx%d\nFast %dx%d\nDeep zoom (CPU)",width,height,(width+1)/2,(height+1)/2,(width+3)/4,(height+3)/4);
    lv_dropdown_set_options(fractal_scale_selector,quality_options);
    lv_obj_add_event_cb(fractal_scale_selector,select_fractal_live_scale,LV_EVENT_VALUE_CHANGED,nullptr);
    metrics=label(info,"Waiting for first frame",4,29);
    work_label=label(info,"",4,47,muted);
    summary=label(info,"",4,65,violet);
    status=label(screen,"LIVE / uncapped",24,686,cyan);
    auto *chart=panel(screen,922,82,334,530);
    label(chart,"CPU AND FPGA / FULL RES FPS",0,0);
    label(chart,"CPU",0,27,cyan); label(chart,"FPGA",66,27,violet);
    label(chart,"Shown on screen / * BENCHMARK",0,49,muted);
    for(int s=0;s<lineup_count;++s) {
        int y=75+s*53;
        label(chart,lab::title(demo_request(s)),0,y);
        row_values[s]=label(chart,"CPU -- / FPGA -- FPS",0,y+16,muted);
        cpu_bars[s]=bar(chart,y+33,cyan); gpu_bars[s]=bar(chart,y+42,violet);
    }
    // Over the chart, not over the picture: the PPA writes that straight to the panel.
    setup_panel=panel(screen,922,82,334,530);lv_obj_add_flag(setup_panel,LV_OBJ_FLAG_HIDDEN);
    label(setup_panel,"SETUP / for development",0,0);
    label(setup_panel,"How the CPU fills triangles.\nThe FPGA draws INTEGER G0 only.",0,40,muted);setup_raster=setup_button(80,setup_raster_key);
    label(setup_panel,"Link to the FPGA. DRAW WITH opens it\nby itself. Pause before a change here.",0,170,muted);setup_link=setup_button(210,setup_link_key);
    label(setup_panel,"Shadows and moving light of the dancer\nand the robot. LIVE only, never BENCH.",0,300,muted);setup_effects=setup_button(340,setup_effects_key);
    menu_button(MenuKey::Scene,24,292);menu_button(MenuKey::Load,326,140);menu_button(MenuKey::Drawer,476,150);
    menu_button(MenuKey::Play,636,160);menu_button(MenuKey::BenchThis,806,160);menu_button(MenuKey::BenchAll,976,160);
    menu_button(MenuKey::Setup,1146,110);
    refresh_chart();
}
void complete() {
    Result r=samples.finish();
    result_for(int(raster),int(mode),int(request.scene),request.load,request.polygon_demo)=r;
    if(const int demo=lineup_index(request);mode==Mode::FPGA && demo>=0)link_results[demo][request.load]=run_link;
    if(request.scene==Scene::Polygon&&request.polygon_demo!=PolygonDemo::Cubes)polygon_result_runs[int(raster)][int(mode)][int(request.polygon_demo)][request.load]=run_id;
    else result_runs[int(raster)][int(mode)][int(request.scene)][request.load]=run_id;
    // Keep schema 2 byte-compatible; variants use a distinct tag/schema and explicit style.
    if(request.scene==Scene::Polygon&&request.polygon_demo!=PolygonDemo::Cubes)
        std::printf("BENCH_VARIANT,3,%s,%s,%s,%d,%d,%d,%d,%lu,%.4f,%.4f,%.4f,%.4f\n",
            mode==Mode::CPU?"CPU":"FPGA",raster_name(raster),polygon_demo_name(request.polygon_demo),int(request.scene),request.load,width,height,
            static_cast<unsigned long>(r.frames),r.render_ms,r.p95_ms,r.pipeline_ms,r.fps);
    else
    std::printf("BENCH,2,%s,%s,%d,%d,%d,%d,%lu,%.4f,%.4f,%.4f,%.4f\n",
        mode==Mode::CPU?"CPU":"FPGA",raster_name(raster),int(request.scene),request.load,width,height,
        static_cast<unsigned long>(r.frames),r.render_ms,r.p95_ms,r.pipeline_ms,r.fps);
    refresh_chart();
    if(suite) {
        if(suite_lineup?advance_lineup(configuration,usable):advance_suite(configuration,available)) { run_frame=0; samples.clear(); run_link={}; return; }
        if(suite_lineup)start_lineup(configuration,usable);else start_suite(configuration,available);
    }
    measuring=false; suite=false; say("COMPLETE / results in RAM + serial CSV"); refresh_chart();
}
void add_fractal_frame_provenance(cJSON *d,const Request &actual) {
    cJSON_AddNumberToObject(d,"fractal_scale",actual.fractal_scale);
    cJSON_AddBoolToObject(d,"actualfractal_live_motion",actual.fractal_live_motion);
    cJSON_AddBoolToObject(d,"actualfractal_deep",actual.fractal_deep);
    cJSON_AddNumberToObject(d,"fractal_source_width",fractal_source_width(actual));
    cJSON_AddNumberToObject(d,"fractal_source_height",fractal_source_height(actual));
    cJSON_AddStringToObject(d,"fractal_sampling_scope","actual displayed frame;nearest expansion to viewport;not LIVE quality selection");
}
cJSON *state() {
    auto *d=cJSON_CreateObject();
    cJSON_AddNumberToObject(d,"boot_id",boot_id); cJSON_AddNumberToObject(d,"run_id",run_id);
    cJSON_AddNumberToObject(d,"scene",int(request.scene)); cJSON_AddNumberToObject(d,"load",request.load);
    cJSON_AddStringToObject(d,"polygon_demo",polygon_demo_name(request.polygon_demo));
    cJSON_AddNumberToObject(d,"fractal_live_scale",fractal_live_scale);
    cJSON_AddBoolToObject(d,"fractal_deep",fractal_deep);cJSON_AddNumberToObject(d,"fractal_deep_doublings",deep_zoom.depth());
    cJSON_AddBoolToObject(d,"displayed_frame_valid",front>=0);
    if(front>=0) {add_fractal_frame_provenance(d,front_request);cJSON_AddNumberToObject(d,"displayed_scene",int(front_request.scene));cJSON_AddNumberToObject(d,"displayed_frame",front_request.frame);}

    cJSON_AddStringToObject(d,"mode",mode==Mode::CPU?"CPU":"FPGA");
    if(front>=0) {cJSON_AddStringToObject(d,"displayed_mode",front_mode==Mode::CPU?"CPU":"FPGA");if(shown_drawer)cJSON_AddStringToObject(d,"displayed_label",lv_label_get_text(drawer_label));}
    cJSON_AddStringToObject(d,"raster",raster_name(raster));
    {auto *o=cJSON_AddObjectToObject(d,"overlay");cJSON_AddNumberToObject(o,"kind",int(overlay.kind));cJSON_AddNumberToObject(o,"sprites",overlay.sprites);cJSON_AddBoolToObject(o,"early",overlay.early);cJSON_AddBoolToObject(o,"was_early",overlay.was_early);cJSON_AddBoolToObject(o,"was_gpu",overlay.was_gpu);cJSON_AddNumberToObject(o,"cpu_strips",overlay.cpu_strips);cJSON_AddNumberToObject(o,"cpu_strips_ms",host_times.strips/1000.0);cJSON_AddNumberToObject(o,"ms",overlay.us/1000.0);}
    cJSON_AddNumberToObject(d,"effects",live_effects);cJSON_AddBoolToObject(d,"still_effects",still_effects);
    cJSON_AddStringToObject(d,"cpu_drawer",cpu_drawer==CpuDrawer::Auto?"auto":cpu_drawer==CpuDrawer::Fast?"fast":"reference");
    cJSON_AddBoolToObject(d,"running",running); cJSON_AddBoolToObject(d,"measuring",measuring); cJSON_AddBoolToObject(d,"suite",suite);
    cJSON_AddNumberToObject(d,"frame",request.frame); cJSON_AddNumberToObject(d,"samples",samples.size());
    sgfx::add_status(d);
    cJSON_AddBoolToObject(d,"strip_mode",dock_gpu::strip_mode());cJSON_AddBoolToObject(d,"strip_negotiated",dock_gpu::strip_negotiated());cJSON_AddNumberToObject(d,"strip_rows",dock_gpu::strip_rows());cJSON_AddBoolToObject(d,"strip_blend",dock_gpu::strip_blend());cJSON_AddBoolToObject(d,"strip_compact",dock_gpu::strip_compact());cJSON_AddStringToObject(d,"strip_failure",dock_gpu::strip_failure());cJSON_AddStringToObject(d,"strip_note",dock_dma_rx::compact_diag());cJSON_AddNumberToObject(d,"strip_failure_us",dock_gpu::strip_failure_us());
    {const auto t=dock_dma_rx::strip_times();cJSON_AddBoolToObject(d,"strip_dma",t.selected);
        // Averages per picture (its rows) since the last strip_dma command, second reads included.
        auto *o=cJSON_AddObjectToObject(d,"strip_dma_times");const double pictures=double(t.rows)/height,scale=pictures?1/(pictures*1000):0;
        cJSON_AddStringToObject(o,"bus",t.ahb?"ahb":"axi");cJSON_AddBoolToObject(o,"faulted",t.faulted);cJSON_AddStringToObject(o,"problem",t.problem);
        cJSON_AddNumberToObject(o,"internal_bytes",double(t.internal_bytes));cJSON_AddNumberToObject(o,"pictures",pictures);
        cJSON_AddNumberToObject(o,"strips",double(t.strips));cJSON_AddNumberToObject(o,"dma_strips",double(t.dma_strips));
        cJSON_AddNumberToObject(o,"refused",double(t.refused));cJSON_AddNumberToObject(o,"lost",double(t.lost));
        cJSON_AddNumberToObject(o,"decode_ms",t.decode_us*scale);cJSON_AddNumberToObject(o,"crc_ms",t.crc_us*scale);
        cJSON_AddNumberToObject(o,"dma_wait_ms",t.wait_us*scale);cJSON_AddNumberToObject(o,"dma_start_ms",t.start_us*scale);cJSON_AddNumberToObject(o,"cache_ms",t.sync_us*scale);}
    cJSON_AddBoolToObject(d,"ready_sleep",ready_sleep::selected());cJSON_AddNumberToObject(d,"ready_sleep_waits",ready_sleep::waits());
    {const auto t=dock_dma_rx::early_end_counts();cJSON_AddNumberToObject(d,"early_ends",t.good);cJSON_AddNumberToObject(d,"early_misses",t.missed);}
    cJSON_AddNumberToObject(d,"tx_starved",dock_dma_tx::starved());
    {const auto t=dock_dma_rx::band_checks();auto *o=cJSON_AddObjectToObject(d,"band_check");cJSON_AddNumberToObject(o,"bands",t.bands);cJSON_AddNumberToObject(o,"stale",t.stale);
        cJSON_AddNumberToObject(o,"late",t.late);cJSON_AddNumberToObject(o,"healed",t.healed);cJSON_AddNumberToObject(o,"stuck",t.stuck);}
    {const auto t=picture_out::times();auto *o=cJSON_AddObjectToObject(d,"picture_out");cJSON_AddNumberToObject(o,"busy_us",t.busy_us);cJSON_AddNumberToObject(o,"pictures",t.pictures);cJSON_AddNumberToObject(o,"waited_us",t.waited_us);}
    {const auto t=dock_gpu::strip_split();auto *o=cJSON_AddObjectToObject(d,"strip_split");cJSON_AddBoolToObject(o,"on",t.selected);
        cJSON_AddNumberToObject(o,"strips",t.strips);cJSON_AddNumberToObject(o,"helped",t.helped);cJSON_AddNumberToObject(o,"us",double(t.us));}
    {const auto t=host_times;cJSON_AddNumberToObject(d,"host_mesh_ms",t.mesh/1000.0);cJSON_AddNumberToObject(d,"host_list_ms",t.list/1000.0);cJSON_AddNumberToObject(d,"host_show_ms",t.show/1000.0);cJSON_AddNumberToObject(d,"host_wait_ms",t.wait/1000.0);cJSON_AddNumberToObject(d,"host_solve_ms",t.solve/1000.0);}
    {const auto totals=dock_gpu::strip_stats();cJSON_AddNumberToObject(d,"strip_rereads_total",double(totals.rereads));cJSON_AddNumberToObject(d,"strip_damaged_total",double(totals.damaged));cJSON_AddNumberToObject(d,"strip_relinks_total",double(totals.relinks));cJSON_AddStringToObject(d,"strip_relink_cause",relink_cause);cJSON_AddNumberToObject(d,"strip_replies_total",double(totals.replies));
        const auto damage=dock_gpu::strip_damage();char text[2*48+1];auto *o=cJSON_AddObjectToObject(d,"strip_damage");
        cJSON_AddNumberToObject(o,"first",damage.first);cJSON_AddNumberToObject(o,"last",damage.last);cJSON_AddNumberToObject(o,"count",damage.count);cJSON_AddNumberToObject(o,"rows",damage.rows);cJSON_AddNumberToObject(o,"stream_offset",damage.stream_offset);
        for(unsigned i=0;i<48;i++)std::snprintf(text+2*i,3,"%02x",damage.bad[i]);
        cJSON_AddStringToObject(o,"bad",text);
        for(unsigned i=0;i<48;i++)std::snprintf(text+2*i,3,"%02x",damage.good[i]);
        cJSON_AddStringToObject(o,"good",text);}
    cJSON_AddNumberToObject(d,"strip_lists",live_work.strip_lists);cJSON_AddNumberToObject(d,"strip_replies",live_work.strip_replies);
    cJSON_AddNumberToObject(d,"strip_list_bytes",live_work.strip_list_bytes);cJSON_AddNumberToObject(d,"strip_reply_bytes",live_work.strip_reply_bytes);
    cJSON_AddNumberToObject(d,"strip_device_cycles",live_work.strip_device_cycles);cJSON_AddNumberToObject(d,"strip_link_ms",live_work.strip_link_us/1000.0);
    cJSON_AddNumberToObject(d,"render_ms",live_render_ms); cJSON_AddNumberToObject(d,"pipeline_ms",live_pipeline_ms);
    cJSON_AddNumberToObject(d,"vertices",live_work.vertices); cJSON_AddNumberToObject(d,"lines",live_work.lines);
    cJSON_AddNumberToObject(d,"triangles",live_work.triangles); cJSON_AddNumberToObject(d,"iterations",live_work.iterations);
    cJSON_AddBoolToObject(d,"device_timing_available",live_work.device_timing_available);
    if(live_work.device_timing_available && live_work.device_clock_hz) {
        cJSON_AddNumberToObject(d,"device_cycles",double(live_work.device_cycles));cJSON_AddNumberToObject(d,"device_clock_hz",live_work.device_clock_hz);
        cJSON_AddNumberToObject(d,"device_ms",device_time_ms(live_work));
        cJSON_AddStringToObject(d,"device_timing_scope","sum_tile_DRAW_accept_to_last_WRITE_included_in_render_ms");
    } else {
        cJSON_AddNullToObject(d,"device_cycles");cJSON_AddNullToObject(d,"device_clock_hz");cJSON_AddNullToObject(d,"device_ms");
    }
    cJSON_AddBoolToObject(d,"transport_timing_available",live_work.transport_timing_available);
    if(live_work.transport_timing_available) {
        cJSON_AddNumberToObject(d,"tx_ms",live_work.tx_us/1000.0);cJSON_AddNumberToObject(d,"ready_wait_ms",live_work.ready_wait_us/1000.0);
        cJSON_AddNumberToObject(d,"rx_ms",live_work.rx_us/1000.0);cJSON_AddNumberToObject(d,"turnaround_ms",live_work.turnaround_us/1000.0);
        cJSON_AddNumberToObject(d,"dma_internal_flush_ms",live_work.dma_internal_flush_us/1000.0);
        cJSON_AddStringToObject(d,"dma_internal_flush_scope","subinterval_of_rx_ms_internal_clock_only_pad_held_high");
        cJSON_AddNumberToObject(d,"tile_read_count",live_work.tile_read_count);
        cJSON_AddNumberToObject(d,"known_clear_tiles",live_work.known_clear_tiles);
        cJSON_AddBoolToObject(d,"tile_bins_used",live_work.tile_bins_used);
        cJSON_AddNumberToObject(d,"tile_bin_tiles",live_work.tile_bin_tiles);
        cJSON_AddNumberToObject(d,"tile_bin_references",live_work.tile_bin_references);
        cJSON_AddNumberToObject(d,"tile_bin_requested_peak_bytes",live_work.tile_bin_requested_peak_bytes);
        cJSON_AddNumberToObject(d,"tile_bin_retained_bytes",live_work.tile_bin_retained_bytes);
        cJSON_AddNumberToObject(d,"tile_bin_heap_peak_bytes",live_work.tile_bin_heap_peak_bytes);
        cJSON_AddNumberToObject(d,"tile_bin_prepare_ms",live_work.tile_bin_prepare_us/1000.0);
        cJSON_AddStringToObject(d,"tile_bin_prepare_scope","subinterval_of_host_prepare_ms_includes_alloc_build_and_temporary_free");
        cJSON_AddStringToObject(d,"tile_bin_memory_scope","requested_and_allocator_usable_bytes_during_build;retained_until_render_return;no_framebuffer_or_DMA_changes");
        cJSON_AddNumberToObject(d,"known_clear_pixels",live_work.known_clear_pixels);
        cJSON_AddBoolToObject(d,"polygon_queue_used",live_work.polygon_queue_used);
        cJSON_AddNumberToObject(d,"polygon_queue_requested_capacity",live_work.polygon_queue_requested_capacity);
        cJSON_AddBoolToObject(d,"model_used",live_work.model_used);
        cJSON_AddNumberToObject(d,"model_instances",live_work.model_instances);
        cJSON_AddNumberToObject(d,"model_load_count",live_work.model_load_count);cJSON_AddNumberToObject(d,"model_pose_count",live_work.model_pose_count);cJSON_AddNumberToObject(d,"model_draw_count",live_work.model_draw_count);
        cJSON_AddNumberToObject(d,"model_drawn_triangles",live_work.model_drawn_triangles);cJSON_AddNumberToObject(d,"model_skipped_triangles",live_work.model_skipped_triangles);cJSON_AddNumberToObject(d,"model_tiles_without_instance",live_work.model_tiles_without_instance);
        cJSON_AddNumberToObject(d,"model_load_ms",live_work.model_load_us/1000.0);cJSON_AddNumberToObject(d,"model_pose_ms",live_work.model_pose_us/1000.0);cJSON_AddNumberToObject(d,"model_draw_ms",live_work.model_draw_us/1000.0);
        cJSON_AddStringToObject(d,"model_scope","per_frame_deltas;model_*_ms_are_sub_intervals_of_render_ms;integer_projection_scene_not_pixel_identical_to_float_cube_scene");
        cJSON_AddNumberToObject(d,"known_clear_saved_framed_bytes",double(live_work.known_clear_saved_framed_bytes));
        cJSON_AddStringToObject(d,"known_clear_saved_bytes_scope","model_CLEAR_plus_readout_base_framing_excludes_sync_prefix_and_idle_clocks");
        cJSON_AddNumberToObject(d,"sync_prefix_bytes",live_work.sync_prefix_bytes);
        cJSON_AddNumberToObject(d,"host_yield_ms",live_work.host_yield_us/1000.0);cJSON_AddNumberToObject(d,"host_yield_count",live_work.host_yield_count);
        cJSON_AddNumberToObject(d,"host_yield_budget_us",20000);
        cJSON *frame_activity=cJSON_AddObjectToObject(d,"dma_activity_frame");
        for(unsigned i=0;i<dma_activity::COUNT;i++) cJSON_AddNumberToObject(frame_activity,dma_activity::names[i],double(live_work.dma_activity.value[i]));
        cJSON_AddNumberToObject(d,"tx_phase_frame_timer_calls",double(live_work.tx_phase_timer_calls));
        cJSON *tx_frame=cJSON_AddObjectToObject(d,"tx_dma_phase_frame_ms");const char *txnames[]={"create","pack","map","enable","transmit","wait","hold","release"};for(unsigned i=0;i<8;i++)cJSON_AddNumberToObject(tx_frame,txnames[i],live_work.tx_phase_us[i]/1000.0);
        cJSON_AddStringToObject(d,"tx_dma_phase_scope","coarsetasksubintervalsofTXincludingpreemption;bothroutesinstrumented;8stagescreatepackmapenabletransmitwaitholdrelease;residualprechecksoutside");
        cJSON *frame_phases=cJSON_AddObjectToObject(d,"dma_phase_frame_ms");
        const char *frame_phase_names[]={"configure","flush","prepare","enable","soft_start","receive","wait","stop","cache_copy"};
        for(unsigned i=0;i<9;i++) cJSON_AddNumberToObject(frame_phases,frame_phase_names[i],live_work.dma_phase_us[i]/1000.0);
        cJSON_AddNumberToObject(d,"dma_frame_read_count",double(live_work.dma_read_count));cJSON_AddNumberToObject(d,"dma_frame_allocation_count",double(live_work.dma_allocation_count));
        cJSON_AddNumberToObject(d,"host_prepare_ms",live_work.host_prepare_us/1000.0);cJSON_AddBoolToObject(d,"host_prefill_skipped",live_work.host_prefill_skipped);cJSON_AddNumberToObject(d,"host_prefill_skipped_bytes",double(live_work.host_prefill_skipped_bytes));cJSON_AddNumberToObject(d,"host_assembly_ms",live_work.host_assembly_us/1000.0);cJSON_AddNumberToObject(d,"codec_ms",live_work.codec_us/1000.0);
        cJSON_AddStringToObject(d,"transport_timing_scope","host_timestamps_TX_bytes_READY_wait_RX_block_DIR_turnaround_included_in_render_ms");
    } else { cJSON_AddNullToObject(d,"tx_ms");cJSON_AddNullToObject(d,"ready_wait_ms");cJSON_AddNullToObject(d,"rx_ms");cJSON_AddNullToObject(d,"turnaround_ms"); }
    cJSON_AddNumberToObject(d,"uptime_ms",esp_timer_get_time()/1000);
    cJSON_AddNumberToObject(d,"width",width);cJSON_AddNumberToObject(d,"height",height);
    cJSON_AddStringToObject(d,"fractal_palette",fractal_palette_name());
    cJSON_AddBoolToObject(d,"visual_profile",visual_profile);
    cJSON_AddBoolToObject(d,"fractal_palette_capability_required",vivid_fractals);
    cJSON_AddBoolToObject(d,"diagnostic_active",diagnostic_active.load());
    cJSON_AddBoolToObject(d,"render_active",render_active);cJSON_AddBoolToObject(d,"step_pending",step_requested);
    // Microseconds each core has had nothing to do, since start (32 bits, wraps), and the time now:
    // the difference of two readings is what is left for another program.
    auto *idle=cJSON_AddArrayToObject(d,"core_idle_us");
    for(int core=0;core<portNUM_PROCESSORS;++core) {
        TaskStatus_t t{};vTaskGetInfo(xTaskGetIdleTaskHandleForCore(core),&t,pdFALSE,eReady);
        cJSON_AddItemToArray(idle,cJSON_CreateNumber(double(uint32_t(t.ulRunTimeCounter))));
    }
    cJSON_AddNumberToObject(d,"core_clock_us",double(uint32_t(esp_timer_get_time())));
    cJSON_AddNumberToObject(d,"completed_frames",completed_frames);cJSON_AddNumberToObject(d,"moved_frames",moved_frames);cJSON_AddNumberToObject(d,"shown_fps",shown_rate.fps());cJSON_AddStringToObject(d,"last_step_error",last_step_error);
    cJSON_AddBoolToObject(d,"link_armed",dock_gpu::armed());cJSON_AddBoolToObject(d,"link_busy",dock_gpu::busy());
    cJSON_AddStringToObject(d,"link_error",dock_gpu::error());
    const auto timing=dock_gpu::timing();
    cJSON_AddNumberToObject(d,"half_us",timing.half_us);cJSON_AddNumberToObject(d,"setup_us",timing.setup_us);cJSON_AddNumberToObject(d,"guard_us",timing.guard_us);
    const auto ns=dock_gpu::timing_ns();
    cJSON_AddStringToObject(d,"transport",dock_gpu::direct_gpio()?"direct_gpio":"gpio_driver");
    cJSON_AddBoolToObject(d,"direct_gpio_compiled",dock_gpu::direct_gpio_compiled());
    const auto txcapture=dock_gpu::tx_capture();auto *capture=cJSON_AddObjectToObject(d,"fpga_tx_capture");
    cJSON_AddBoolToObject(capture,"available",txcapture.available);cJSON_AddBoolToObject(capture,"meta_trusted",txcapture.meta_trusted);cJSON_AddNumberToObject(capture,"meta_status",txcapture.meta_status);
    cJSON_AddBoolToObject(capture,"trusted",txcapture.trusted);cJSON_AddNumberToObject(capture,"caps",txcapture.caps);cJSON_AddNumberToObject(capture,"edges",txcapture.edges);cJSON_AddNumberToObject(capture,"flags_length",txcapture.flags_length);cJSON_AddNumberToObject(capture,"generation",txcapture.generation);cJSON_AddBoolToObject(capture,"edge_count_valid",txcapture.trusted && (txcapture.flags_length&5)==5 && !(txcapture.flags_length&2) && (txcapture.flags_length>>8)==8);
    char badhex[17]{};const char *hexdigits="0123456789abcdef";for(unsigned i=0;i<8;i++){badhex[2*i]=hexdigits[txcapture.bytes[i]>>4];badhex[2*i+1]=hexdigits[txcapture.bytes[i]&15];}cJSON_AddStringToObject(capture,"bad_request_hex",badhex);
    cJSON_AddStringToObject(capture,"scope","explicitGPIOqueriesofFPGAretainedmalformedrequest;edgesSYSobservednotcalibratedphysicalwaveform");
    cJSON_AddBoolToObject(d,"arm_warmup_verified",dock_gpu::arm_warmup_verified());
    cJSON_AddNumberToObject(d,"stream_origin_requested",dock_gpu::stream_origin());cJSON_AddBoolToObject(d,"stream_origin_diagnostic_requested",dock_gpu::stream_origin()!=0);
    cJSON_AddStringToObject(d,"tx_scope",dock_gpu::tx_scope());
    cJSON_AddStringToObject(d,"tx_route",dock_gpu::tx_route());
    cJSON_AddStringToObject(d,"tx_phase",dock_gpu::tx_phase_positive()?"positive_standard":"negative_baseline");
    cJSON_AddStringToObject(d,"tx_mode",dock_gpu::tx_mode()?"persistent_dma":"gpio");
    cJSON_AddNumberToObject(d,"tx_frequency_hz",dock_gpu::tx_rate());
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    auto tx=dock_dma_tx::counters();auto *txj=cJSON_AddObjectToObject(d,"persistent_tx");
    cJSON_AddNumberToObject(txj,"last_write_elapsed_us",double(dock_dma_tx::last_elapsed_us()));
    cJSON_AddBoolToObject(txj,"initialized",dock_dma_tx::initialized());cJSON_AddBoolToObject(txj,"pair_verified",dock_dma_tx::pair_verified());
    cJSON_AddStringToObject(txj,"stage",dock_dma_tx::stage());cJSON_AddNumberToObject(txj,"error",dock_dma_tx::last_error());
    cJSON_AddNumberToObject(txj,"payload_allocations",tx.allocations);cJSON_AddNumberToObject(txj,"unit_allocations",tx.unit_allocations);cJSON_AddNumberToObject(txj,"payload_frees",tx.payload_frees);cJSON_AddNumberToObject(txj,"deletes",tx.deletes);cJSON_AddNumberToObject(txj,"enables",tx.enables);cJSON_AddNumberToObject(txj,"disables",tx.disables);
    cJSON_AddNumberToObject(txj,"transmits",tx.transmits);cJSON_AddNumberToObject(txj,"completions",tx.completions);cJSON_AddNumberToObject(txj,"bytes",tx.bytes);cJSON_AddNumberToObject(txj,"copy_bytes",tx.copy_bytes);cJSON_AddNumberToObject(txj,"dma_bytes",tx.dma_bytes);cJSON_AddNumberToObject(txj,"dma_capacity_bytes",2688);cJSON_AddNumberToObject(txj,"internal_lanes",16);cJSON_AddNumberToObject(txj,"physical_data_pins",8);
    uint64_t txcounts[8];parlio_tx_dock_counts64(txcounts);const char *txnames[]={"driver_core_resets","driver_fifo_resets","driver_gdma_starts","driver_gdma_resets","driver_cache_calls","driver_cache_bytes","driver_eof","driver_mounts"};
    for(unsigned i=0;i<8;i++)cJSON_AddNumberToObject(txj,txnames[i],txcounts[i]);
    const auto route=dock_dma_tx::route_stats();auto *routejson=cJSON_AddObjectToObject(txj,"data_route");cJSON_AddBoolToObject(routejson,"fixed",route.fixed);cJSON_AddBoolToObject(routejson,"pads_ready",route.pads_ready);cJSON_AddBoolToObject(routejson,"tx_owner",route.tx_owner);cJSON_AddBoolToObject(routejson,"oe_off_verified",route.oe_off_verified);cJSON_AddBoolToObject(routejson,"oe_on_verified",route.oe_on_verified);
    cJSON_AddNumberToObject(routejson,"profile_installs",route.installs);cJSON_AddNumberToObject(routejson,"profile_hits",route.hits);cJSON_AddNumberToObject(routejson,"module_oe_enables",route.oe_enables);cJSON_AddNumberToObject(routejson,"module_oe_disables",route.oe_disables);cJSON_AddNumberToObject(routejson,"guard_failures",route.guard_failures);cJSON_AddStringToObject(routejson,"scope","ownedDATAmatrixCPUOEregisterreadback;notanelectricalhighZmeasurement");
    const auto txphases=dock_dma_tx::phase_stats();const char *txphase_names[]={"create","pack","map","enable","transmit","wait","hold","release"};auto *txphasejson=cJSON_AddObjectToObject(txj,"phase_total_ms");for(unsigned i=0;i<8;i++)cJSON_AddNumberToObject(txphasejson,txphase_names[i],txphases.us[i]/1000.0);cJSON_AddNumberToObject(txj,"phase_timer_calls",double(txphases.timer_calls));
    const auto txdebug=dock_dma_tx::debug();char packedhex[65]{};const char *digits="0123456789abcdef";
    for(unsigned i=0;i<txdebug.packed_bytes;i++){packedhex[2*i]=digits[txdebug.packed[i]>>4];packedhex[2*i+1]=digits[txdebug.packed[i]&15];}
    cJSON_AddStringToObject(txj,"last_packed_hex",packedhex);cJSON_AddNumberToObject(txj,"last_packed_total_bytes",txdebug.total_packed_bytes);
    cJSON_AddBoolToObject(txj,"before_phase_verified",txdebug.before_phase_verified);auto *before=cJSON_AddArrayToObject(txj,"before_submit_i_o_matrix_inverse");for(auto v:txdebug.before_submit)cJSON_AddItemToArray(before,cJSON_CreateNumber(v));
    cJSON_AddBoolToObject(txj,"submit_phase_verified",txdebug.submit_phase_verified);cJSON_AddBoolToObject(txj,"complete_phase_verified",txdebug.complete_phase_verified);
    auto *submitted=cJSON_AddArrayToObject(txj,"after_submit_i_o_matrix_inverse");auto *completed=cJSON_AddArrayToObject(txj,"after_complete_i_o_matrix_inverse");
    for(unsigned i=0;i<3;i++){cJSON_AddItemToArray(submitted,cJSON_CreateNumber(txdebug.after_submit[i]));cJSON_AddItemToArray(completed,cJSON_CreateNumber(txdebug.after_complete[i]));}
    auto *snapshots=cJSON_AddArrayToObject(txj,"register_snapshots");
    for(unsigned i=0;i<4;i++){auto *a=cJSON_CreateArray();cJSON_AddItemToArray(snapshots,a);cJSON_AddItemToArray(a,cJSON_CreateBool(txdebug.captured[i]));for(auto v:txdebug.registers[i])cJSON_AddItemToArray(a,cJSON_CreateNumber(v));}
    cJSON_AddStringToObject(txj,"snapshot_scope","before_attach,after_attach,after_enable,after_completion;columns=captured,tx_clk_cfg,tx_genrl_cfg,tx_data_cfg,tx_start_cfg,tx_st0,clock_mux,clock_level;CPUobservationsnotwaveform");
    cJSON_AddStringToObject(txj,"warmup_scope","ARM capability probes and initial RX warmup use GPIO; TX starts only after continuous RX session starts; no failure fallback");
#endif
    cJSON_AddStringToObject(d,"dma_rx_mode",dock_gpu::dma_rx_mode());
    cJSON_AddStringToObject(d,"dma_capture_scope",!std::strcmp(dock_gpu::dma_rx_mode(),"continuous")?"bounded_observed_stream_window":"finite_fixed_capture");
    const auto stream=dock_gpu::stream_stats();
    auto *stream_json=cJSON_AddObjectToObject(d,"dma_stream");
    cJSON_AddStringToObject(stream_json,"rate_profile",dma_stream::rate_profile);
    cJSON_AddStringToObject(stream_json,"profile",dma_stream::profile_name);cJSON_AddNumberToObject(stream_json,"block_bytes",dma_stream::block_bytes);cJSON_AddNumberToObject(stream_json,"ring_nodes",dma_stream::ring_nodes);cJSON_AddNumberToObject(stream_json,"ring_bytes",dma_stream::ring_bytes);cJSON_AddNumberToObject(stream_json,"stash_bytes",dma_stream::stash_bytes);cJSON_AddNumberToObject(stream_json,"window_capacity",dma_stream::window_bytes);
    cJSON_AddNumberToObject(stream_json,"descriptor_allocated",stream.descriptor_allocated);cJSON_AddNumberToObject(stream_json,"descriptor_count",stream.descriptor_count);cJSON_AddBoolToObject(stream_json,"descriptor_mounted",stream.descriptor_mounted);cJSON_AddBoolToObject(stream_json,"descriptor_linked",stream.descriptor_linked);cJSON_AddBoolToObject(stream_json,"descriptor_contiguous",stream.descriptor_contiguous);
    auto *descriptor_sizes=cJSON_AddArrayToObject(stream_json,"descriptor_sizes"),*descriptor_buffers=cJSON_AddArrayToObject(stream_json,"descriptor_buffers"),*descriptor_next=cJSON_AddArrayToObject(stream_json,"descriptor_next");
    for(unsigned i=0;i<dma_stream::ring_nodes && i<sizeof(stream.descriptor_sizes)/sizeof(stream.descriptor_sizes[0]);i++){cJSON_AddItemToArray(descriptor_sizes,cJSON_CreateNumber(stream.descriptor_sizes[i]));cJSON_AddItemToArray(descriptor_buffers,cJSON_CreateNumber(stream.descriptor_buffers[i]));cJSON_AddItemToArray(descriptor_next,cJSON_CreateNumber(stream.descriptor_next[i]));}
    cJSON_AddStringToObject(stream_json,"descriptor_readback_scope","CPU-mounted_descriptor_fields;not_a_DMA_generation_or_electrical_edge_counter");
    cJSON_AddNumberToObject(stream_json,"clock_source_selector",stream.clock_source_selector);cJSON_AddNumberToObject(stream_json,"clock_divider",stream.clock_divider);cJSON_AddNumberToObject(stream_json,"clock_numerator",stream.clock_numerator);cJSON_AddNumberToObject(stream_json,"clock_denominator",stream.clock_denominator);cJSON_AddNumberToObject(stream_json,"clock_actual_hz",stream.clock_actual_hz);cJSON_AddBoolToObject(stream_json,"clock_verified",stream.clock_verified);

    cJSON_AddBoolToObject(stream_json,"started",stream.started);
    cJSON_AddNumberToObject(stream_json,"write_cursor32",stream.write_cursor32);cJSON_AddNumberToObject(stream_json,"read_cursor32",stream.read_cursor32);cJSON_AddNumberToObject(stream_json,"coordinate_origin",stream.origin);cJSON_AddNumberToObject(stream_json,"session_id",double(stream.session_id));
    cJSON_AddNumberToObject(stream_json,"absolute_published",double(stream.origin+stream.published_bytes));cJSON_AddNumberToObject(stream_json,"absolute_consumed",double(stream.origin+stream.consumed_bytes));cJSON_AddNumberToObject(stream_json,"last_window_base",double(stream.last_window_base));cJSON_AddBoolToObject(stream_json,"origin_diagnostic",stream.origin!=0);
    cJSON_AddStringToObject(stream_json,"coordinate_scope","uint32moduloISRqueue;task64absoluteparser;published_consumedactualbytesrelativetodeclaredorigin;sessionresetonrearm;rawcursorfieldsmodulo32");
    cJSON_AddNumberToObject(stream_json,"published_bytes",stream.published_bytes);cJSON_AddNumberToObject(stream_json,"consumed_bytes",stream.consumed_bytes);
    cJSON_AddNumberToObject(stream_json,"partial_callbacks",stream.partial_callbacks);cJSON_AddNumberToObject(stream_json,"eof_callbacks",stream.eof_callbacks);
    cJSON_AddNumberToObject(stream_json,"isr_copy_bytes",stream.isr_copy_bytes);cJSON_AddNumberToObject(stream_json,"stash_overruns",stream.stash_overruns);
    cJSON_AddNumberToObject(stream_json,"order_errors",stream.order_errors);cJSON_AddNumberToObject(stream_json,"lost_bytes",stream.lost_bytes);
    cJSON_AddNumberToObject(stream_json,"fifo_overflows",stream.fifo_overflows);cJSON_AddNumberToObject(stream_json,"timeouts",stream.timeouts);
    cJSON_AddNumberToObject(stream_json,"packets",stream.packets);cJSON_AddNumberToObject(stream_json,"last_window_bytes",stream.last_window_bytes);
    cJSON_AddNumberToObject(stream_json,"last_match_offset",stream.last_match_offset);cJSON_AddNumberToObject(stream_json,"last_match_end",stream.last_match_end);
    cJSON_AddNumberToObject(stream_json,"capture_stops",stream.capture_stops);cJSON_AddNumberToObject(stream_json,"ready_tail_stops",stream.ready_tail_stops);cJSON_AddNumberToObject(stream_json,"budget_stops",stream.budget_stops);cJSON_AddNumberToObject(stream_json,"late_callback_bytes",stream.late_callback_bytes);
    cJSON_AddBoolToObject(stream_json,"last_ready_latch_valid",stream.last_ready_latch_valid);
    cJSON_AddNumberToObject(stream_json,"last_stop_reason",stream.last_stop_reason);cJSON_AddNumberToObject(stream_json,"last_stop_offset",stream.last_stop_offset);cJSON_AddNumberToObject(stream_json,"last_ready_latch_offset",stream.last_ready_latch_offset);
    cJSON_AddNumberToObject(stream_json,"capture_budget_bytes",dma_stream::capture_budget);cJSON_AddNumberToObject(stream_json,"stash_reserve_bytes",dma_stream::late_reserve);
    {uint32_t recovered=0,empty=0;parlio_rx_dock_resync_counts(&recovered,&empty);cJSON_AddNumberToObject(stream_json,"recovered_blocks",recovered);cJSON_AddNumberToObject(stream_json,"empty_interrupts",empty);cJSON_AddBoolToObject(stream_json,"header_close",dock_dma_rx::get_header_close());}
    cJSON_AddStringToObject(stream_json,"capture_stop_reasons","1_READY_low_latch_plus_callback_after_full_CRC_candidate,2_epoch_budget,3_body_end_from_CRC_checked_header;success_still_requires_unique_finalize");
    cJSON_AddNumberToObject(stream_json,"parser_result",stream.parser_result);
    const auto stream_timing=dock_gpu::stream_timing();
    auto *timing_json=cJSON_AddObjectToObject(d,"dma_stream_timing");
    for(unsigned i=0;i<dma_stream::TIMING_COUNT;i++) {
        const bool missing=(i==dma_stream::FIRST_HEADER_INDEX || i==dma_stream::FIRST_HEADER_PREFIX_INDEX) && stream_timing.value[i]==UINT32_MAX;
        cJSON_AddNumberToObject(timing_json,dma_stream::timing_names[i],missing?-1.0:double(stream_timing.value[i]));
    }
    cJSON_AddStringToObject(timing_json,"scope","successive_callback_gap_excludes_first_setup;first_callback_includes_initial_API_startup;not_hardware_IRQ_latency;timestamps_low32_us");
    cJSON_AddBoolToObject(timing_json,"failure_captured",stream_timing.failure_captured);
    cJSON_AddStringToObject(stream_json,"loss_detection_scope","stash_and_callback_order_not_proof_against_whole_DMA_ring_laps");
    if(stream_timing.failure_captured) {
        auto *hardware=cJSON_AddObjectToObject(timing_json,"first_failure_hardware");
        for(unsigned i=0;i<dma_stream::hardware_count;i++) cJSON_AddNumberToObject(hardware,dma_stream::hardware_names[i],stream_timing.hardware[i]);
        cJSON_AddStringToObject(hardware,"scope","live_owned_AXI_registers;descriptor_metadata_cached_no_invalidation_before_cleanup");
        auto *stopped=cJSON_AddObjectToObject(timing_json,"after_stop_descriptor_snapshot");
        for(unsigned i=0;i<dma_stream::hardware_count;i++) cJSON_AddNumberToObject(stopped,dma_stream::hardware_names[i],stream_timing.stopped_hardware[i]);
        cJSON_AddStringToObject(stopped,"scope","after_public_disable;descriptor_M2C_invalidated;no_success_path_sync_added");
        auto *history=cJSON_AddArrayToObject(timing_json,"first_failure_callback_history");
        for(unsigned i=0;i<32;i++) if(stream_timing.history[i][0]) {
            auto *row=cJSON_CreateArray();for(unsigned j=0;j<7;j++) cJSON_AddItemToArray(row,cJSON_CreateNumber(stream_timing.history[i][j]));cJSON_AddItemToArray(history,row);
        }
        char head[257]{},tail[257]{};
        for(unsigned i=0;i<stream_timing.head_bytes;i++) std::snprintf(head+i*2,3,"%02x",stream_timing.head[i]);
        for(unsigned i=0;i<stream_timing.tail_bytes;i++) std::snprintf(tail+i*2,3,"%02x",stream_timing.tail[i]);
        cJSON_AddStringToObject(timing_json,"failure_head_hex",head);cJSON_AddStringToObject(timing_json,"failure_tail_hex",tail);
        cJSON_AddNumberToObject(timing_json,"failure_head_bytes",stream_timing.head_bytes);cJSON_AddNumberToObject(timing_json,"failure_tail_bytes",stream_timing.tail_bytes);
        cJSON_AddStringToObject(timing_json,"header_diagnostic_scope","expected_header_sequence_metadata_and_headerCRC_only;not_payloadCRC_acceptance");
        cJSON_AddStringToObject(timing_json,"history_columns","callback_serial,enter_us32,duration_us,producer_before,data_offset,first_word,last_word");
    }
    cJSON_AddStringToObject(d,"dma_scope",dock_gpu::dma_scope());
    cJSON_AddBoolToObject(d,"dma_opt_success_snapshot",dock_gpu::dma_optimize_success_snapshot());
    cJSON_AddBoolToObject(d,"dma_opt_zero_copy_view",dock_gpu::dma_optimize_zero_copy_view());
    cJSON_AddBoolToObject(d,"dma_opt_reuse_stream_crc",dock_gpu::dma_optimize_reuse_stream_crc());
    cJSON_AddNumberToObject(d,"dma_opt_spin_us",dock_gpu::dma_optimize_spin_budget_us());
    cJSON_AddNumberToObject(d,"tx_reset_policy",dock_gpu::tx_reset_policy());
    {const auto drive=dock_gpu::clock_drive_state();auto *cd=cJSON_AddObjectToObject(d,"clock_drive");
     cJSON_AddNumberToObject(cd,"requested",drive.requested);cJSON_AddNumberToObject(cd,"applied_cap",drive.applied);cJSON_AddNumberToObject(cd,"live_cap",drive.live);
     cJSON_AddBoolToObject(cd,"verified",drive.verified);cJSON_AddNumberToObject(cd,"applies",drive.applies);cJSON_AddNumberToObject(cd,"legacy_cap",0);
     cJSON_AddStringToObject(cd,"scope","GPIO16_CLK_only;SDK_enum_0_weak_1_stronger_2_default_3_strongest;register_readback_not_pad_current");}
    cJSON_AddBoolToObject(d,"qualified_demo_profile",qualified_demo_profile);
    {const auto drive=dock_gpu::data_drive_state();auto *dd=cJSON_AddObjectToObject(d,"data_drive");
     cJSON_AddBoolToObject(dd,"available",drive.available);cJSON_AddNumberToObject(dd,"requested",drive.requested);
     auto *ap=cJSON_AddArrayToObject(dd,"applied_caps");auto *lv=cJSON_AddArrayToObject(dd,"live_caps");auto *pn=cJSON_AddArrayToObject(dd,"pins");
     const int data_pins[8]={18,19,5,3,4,2,48,47};for(unsigned i=0;i<8;++i){cJSON_AddItemToArray(ap,cJSON_CreateNumber(drive.applied[i]));cJSON_AddItemToArray(lv,cJSON_CreateNumber(drive.live[i]));cJSON_AddItemToArray(pn,cJSON_CreateNumber(data_pins[i]));}
     cJSON_AddBoolToObject(dd,"verified",drive.verified);cJSON_AddBoolToObject(dd,"pad_unchanged",drive.pad_unchanged);cJSON_AddNumberToObject(dd,"applies",drive.applies);
     cJSON_AddStringToObject(dd,"scope","GFX_DATA_D0_D7_only;minus1_legacy_CAP0;SDK_enum;register_readback_not_pad_current");}
    cJSON_AddStringToObject(d,"gpio_rx_period_scope",!dock_gpu::dma_rx_frequency()?"all_responses":(!std::strcmp(dock_gpu::dma_scope(),"bulk")?"ordinary_responses_only":"capability_probes_only"));
    cJSON_AddStringToObject(d,"echo_transport",dock_gpu::dma_rx_frequency() && !std::strcmp(dock_gpu::dma_scope(),"all")?"parlio_dma_master":"gpio");
    cJSON_AddBoolToObject(d,"tile_bins_enabled",dock_gpu::tile_bins());
    cJSON_AddBoolToObject(d,"host_prefill_skip_enabled",dock_gpu::host_prefill_skip());
    cJSON_AddBoolToObject(d,"empty_tiles_enabled",dock_gpu::empty_tiles());
    cJSON_AddBoolToObject(d,"triangle_batch_enabled",dock_gpu::triangle_batch());
    cJSON_AddBoolToObject(d,"polygon_queue_enabled",dock_gpu::frame_batch_queue_enabled());
    cJSON_AddBoolToObject(d,"triangle_batch_negotiated",dock_gpu::triangle_batch_negotiated());
    cJSON_AddBoolToObject(d,"model_enabled",dock_gpu::model_mode()&&model_scene_enabled());
    cJSON_AddBoolToObject(d,"model_negotiated",dock_gpu::model_negotiated());
    cJSON_AddBoolToObject(d,"model_resident",dock_gpu::model_resident());
    cJSON_AddStringToObject(d,"readout_mode",dock_gpu::readout_tile()?"tile":"row");
    cJSON_AddBoolToObject(d,"dma_rx_compiled",dock_gpu::dma_rx_compiled());
    cJSON_AddBoolToObject(d,"dma_persistent_enabled",dock_gpu::dma_persistent_enabled());
    cJSON_AddBoolToObject(d,"dma_context_recreated_per_response",dock_gpu::dma_recreate_each_response());
    cJSON_AddBoolToObject(d,"dma_sync_negotiated",dock_gpu::sync_negotiated());
    cJSON_AddStringToObject(d,"rx_transport",dock_gpu::rx_transport());
    cJSON_AddNumberToObject(d,"dma_rx_source_hz",dock_gpu::dma_rx_source_frequency());
    cJSON_AddNumberToObject(d,"dma_rx_clock_divider",dock_gpu::dma_rx_clock_divider());
    cJSON_AddStringToObject(d,"dma_rx_actual_freq_scope","SDK_cached_clock_source_full_fractional_divider_derived_not_pad_waveform");
    const auto plan=dock_gpu::dma_rx_clock_plan();auto *clockplan=cJSON_AddObjectToObject(d,"dma_rx_clock_plan");cJSON_AddNumberToObject(clockplan,"requested_hz",plan.requested_hz);cJSON_AddNumberToObject(clockplan,"source_hz",plan.source_hz);cJSON_AddNumberToObject(clockplan,"integer",plan.integer);cJSON_AddNumberToObject(clockplan,"numerator",plan.numerator);cJSON_AddNumberToObject(clockplan,"denominator",plan.denominator);cJSON_AddNumberToObject(clockplan,"sdk_actual_hz",plan.sdk_actual_hz);cJSON_AddNumberToObject(clockplan,"exact_hz_numerator",double(plan.exact_hz_numerator));cJSON_AddNumberToObject(clockplan,"exact_hz_denominator",double(plan.exact_hz_denominator));cJSON_AddBoolToObject(clockplan,"driver_verified",plan.driver_verified);cJSON_AddBoolToObject(clockplan,"restore_verified",plan.restore_verified);
    if(!render_active){const auto phase=dock_gpu::dma_rx_input_phase();auto *phasej=cJSON_AddObjectToObject(d,"rx_sample_phase");cJSON_AddStringToObject(phasej,"mode",phase.positive?"positive":"negative");cJSON_AddNumberToObject(phasej,"expected_i",phase.positive);cJSON_AddNumberToObject(phasej,"expected_o",phase.positive);cJSON_AddNumberToObject(phasej,"nominal_io_xor",0);cJSON_AddBoolToObject(phasej,"configured_verified",phase.configured_verified);cJSON_AddBoolToObject(phasej,"reset_verified",phase.reset_verified);cJSON_AddBoolToObject(phasej,"receive_verified",phase.receive_verified);cJSON_AddBoolToObject(phasej,"completed_verified",phase.completed_verified);cJSON_AddNumberToObject(phasej,"completed_i",phase.completed_i);cJSON_AddNumberToObject(phasej,"completed_o",phase.completed_o);cJSON_AddNumberToObject(phasej,"before_i",phase.before_i);cJSON_AddNumberToObject(phasej,"before_o",phase.before_o);cJSON_AddNumberToObject(phasej,"reset_i",phase.reset_i);cJSON_AddNumberToObject(phasej,"reset_o",phase.reset_o);cJSON_AddNumberToObject(phasej,"receive_i",phase.receive_i);cJSON_AddNumberToObject(phasej,"receive_o",phase.receive_o);cJSON_AddStringToObject(phasej,"scope","SDK_NEG_i0_o0_or_POS_i1_o1;unchanged_GPIOmatrix;nominal_output_parity_same;no_measured_PAD_phase_claim");}
    cJSON_AddBoolToObject(d,"stream_failure_dump_available",dock_gpu::failed_stream_window_available());


    cJSON_AddNumberToObject(d,"dma_rx_freq_hz",dock_gpu::dma_rx_frequency());cJSON_AddNumberToObject(d,"dma_rx_actual_freq_hz",dock_gpu::dma_rx_actual_frequency());
    cJSON_AddNumberToObject(d,"half_ns",ns.half_ns);cJSON_AddNumberToObject(d,"setup_ns",ns.setup_ns);cJSON_AddNumberToObject(d,"guard_ns",ns.guard_ns);
    cJSON_AddNumberToObject(d,"nominal_clock_ceiling_hz",500000000.0/ns.half_ns);
    if(!render_active) { const auto counters=dock_gpu::stats();
        cJSON_AddNumberToObject(d,"arm_init_ms",counters.arm_init_us/1000.0);cJSON_AddStringToObject(d,"arm_init_scope","lastsuccessfulARMincludes150msstartupcapabilitiesandexplicitCPUvalidatedRXwarmup;excludedfromframeactivity");
        cJSON_AddNumberToObject(d,"arm_warmup_words",counters.arm_warmup_words);cJSON_AddNumberToObject(d,"arm_warmup_tiles",counters.arm_warmup_tiles);cJSON_AddNumberToObject(d,"arm_init_exchanges",counters.arm_init_exchanges);cJSON_AddNumberToObject(d,"arm_init_link_bytes",counters.arm_init_bytes);
        cJSON_AddNumberToObject(d,"batch_probe_count",counters.batch_probe_count);cJSON_AddNumberToObject(d,"batch_probe_triangles",counters.batch_probe_triangles);cJSON_AddNumberToObject(d,"batch_probe_verified_words",counters.batch_probe_words);cJSON_AddNumberToObject(d,"batch_probe_last_wire_bytes",counters.batch_probe_last_bytes);cJSON_AddNumberToObject(d,"batch_probe_last_dma_bytes",counters.batch_probe_last_dma_bytes);
        cJSON_AddNumberToObject(d,"tile_probe_verified_tiles",counters.probe_tiles);cJSON_AddNumberToObject(d,"tile_probe_verified_pixels",counters.probe_pixels);
        cJSON_AddBoolToObject(d,"all_scenes_negotiated",dock_gpu::all_scenes_negotiated());
        cJSON_AddBoolToObject(d,"frame_timing_enabled",dock_gpu::frame_timing());
        cJSON_AddBoolToObject(d,"frame_timing_negotiated",dock_gpu::frame_timing_negotiated());
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS && CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER && CONFIG_FREERTOS_RUN_TIME_COUNTER_TYPE_U64
        cJSON_AddBoolToObject(d,"task_runtime_us_available",true);
#else
        cJSON_AddBoolToObject(d,"task_runtime_us_available",false);
#endif
        cJSON_AddBoolToObject(d,"tx_observation_available",dock_gpu::tx_fast_pack_available());
        cJSON_AddBoolToObject(d,"tx_observation_enabled",dock_gpu::tx_observation());
        cJSON_AddBoolToObject(d,"tx_fast_pack_available",dock_gpu::tx_fast_pack_available());
        cJSON_AddBoolToObject(d,"tx_fast_pack_enabled",dock_gpu::tx_fast_pack());
        cJSON_AddBoolToObject(d,"tx_fast_pack_observed",dock_gpu::tx_fast_pack_observed());
        cJSON_AddBoolToObject(d,"tx_fast_pack_actual",dock_gpu::tx_fast_pack_actual());
        cJSON_AddStringToObject(d,"tx_fast_pack_path",dock_gpu::tx_fast_pack_path());
        cJSON_AddStringToObject(d,"tx_fast_pack_scope","last_GFX_TX_DMA_pack;word32_actual;unaligned_or_overlap_keeps_bytewise;selection_alone_is_not_execution");
        cJSON_AddNumberToObject(d,"scene_batches",counters.scene_batches);cJSON_AddNumberToObject(d,"scene_records",counters.scene_records);
        cJSON_AddNumberToObject(d,"scene_upload_batches",counters.scene_upload_batches);cJSON_AddNumberToObject(d,"scene_upload_records",counters.scene_upload_records);
        cJSON_AddNumberToObject(d,"link_exchanges",counters.exchanges);cJSON_AddNumberToObject(d,"link_rows",counters.rows);cJSON_AddNumberToObject(d,"link_tiles",counters.tiles);cJSON_AddNumberToObject(d,"link_tile_crc_reused",counters.tile_crc_reused);
        cJSON_AddNumberToObject(d,"tx_gpio_requests",counters.gpio_requests);cJSON_AddNumberToObject(d,"tx_gpio_request_bytes",counters.gpio_request_bytes);cJSON_AddNumberToObject(d,"link_bytes",counters.bytes);cJSON_AddNumberToObject(d,"link_errors",counters.errors);
        const auto trace=dock_gpu::trace();
        if(trace.failed) {
            char request_hex[17],response_hex[257];
            for(unsigned i=0;i<8;++i) std::snprintf(request_hex+i*2,3,"%02x",trace.request[i]);
            for(unsigned i=0;i<trace.response_bytes && i<128;++i) std::snprintf(response_hex+i*2,3,"%02x",trace.response[i]);
            response_hex[std::min<uint32_t>(trace.response_bytes,128)*2]=0;
            cJSON_AddStringToObject(d,"last_request_hex8",request_hex);cJSON_AddStringToObject(d,"last_response_hex",response_hex);
            cJSON_AddNumberToObject(d,"last_response_bytes",trace.response_bytes);cJSON_AddBoolToObject(d,"last_response_trusted",false);
            cJSON_AddBoolToObject(d,"dma_burst_clock_count_known",trace.dma_burst_clocks!=0);
            cJSON_AddNumberToObject(d,"dma_scheduled_burst_clocks",trace.dma_burst_clocks);
            cJSON_AddStringToObject(d,"dma_last_stage",trace.dma_stage);cJSON_AddBoolToObject(d,"dma_rmt_done",trace.dma_rmt_done);cJSON_AddBoolToObject(d,"dma_rx_done",trace.dma_rx_done);
            cJSON_AddNumberToObject(d,"dma_ready_before_cleanup",trace.dma_ready_before_cleanup);
            cJSON_AddNumberToObject(d,"dma_clock_before_cleanup",trace.dma_clock_before_cleanup);cJSON_AddNumberToObject(d,"dma_snapshot_error",trace.dma_snapshot_error);
        }
        cJSON_AddNumberToObject(d,"last_response_total_bytes",trace.response_total_bytes);cJSON_AddBoolToObject(d,"last_response_truncated",trace.response_truncated);
        cJSON_AddBoolToObject(d,"dma_sync_valid",counters.dma_sync_valid);
        cJSON_AddStringToObject(d,"link_bytes_scope","TX_bytes_plus_CRC_verified_response_framing_including_sync_prefix_excluding_idle_clocks");
        cJSON_AddNumberToObject(d,"link_sync_prefix_bytes",counters.sync_prefix_bytes);cJSON_AddNumberToObject(d,"dma_sync_offset",counters.dma_sync_offset);
        cJSON_AddNumberToObject(d,"dma_capture_margin_bytes",16);cJSON_AddNumberToObject(d,"dma_capture_ordinary_bytes",24);cJSON_AddNumberToObject(d,"dma_capture_row_bytes",90);
        cJSON *total_activity=cJSON_AddObjectToObject(d,"dma_activity_total");
        for(unsigned i=0;i<dma_activity::COUNT;i++) cJSON_AddNumberToObject(total_activity,dma_activity::names[i],double(counters.dma_activity.value[i]));
        cJSON_AddStringToObject(d,"dma_activity_scope","cumulative_actual_calls_or_successful_allocations;cache_bytes_requested;copies_module_and_driver_not_framebuffer");
        cJSON *phase_totals=cJSON_AddObjectToObject(d,"dma_phase_total_us");
        const char *phase_names[]={"configure","flush","prepare","enable","soft_start","receive","wait","stop","cache_copy"};
        for(unsigned i=0;i<9;i++) cJSON_AddNumberToObject(phase_totals,phase_names[i],double(counters.dma_phase_us[i]));
        cJSON_AddNumberToObject(d,"dma_read_count",double(counters.dma_read_count));cJSON_AddNumberToObject(d,"dma_allocation_count",double(counters.dma_allocation_count));
        cJSON_AddBoolToObject(d,"dma_last_context_recreated",counters.dma_context_recreated);cJSON_AddNumberToObject(d,"dma_last_recreate_us",double(counters.dma_recreate_us));
        cJSON_AddNumberToObject(d,"dma_last_flush_us",double(counters.dma_last_flush_us));cJSON_AddNumberToObject(d,"dma_flush_total_us",double(counters.dma_flush_total_us));
        cJSON_AddBoolToObject(d,"dma_group_exclusive_verified",counters.dma_group_exclusive_verified);
        cJSON_AddBoolToObject(d,"dma_flush_apb_reset",counters.dma_flush_apb_reset);
        cJSON_AddNumberToObject(d,"dma_rx_write_bits_before",counters.dma_rx_write_before);cJSON_AddNumberToObject(d,"dma_rx_write_bits_after",counters.dma_rx_write_after);
        cJSON_AddNumberToObject(d,"dma_rx_read_bits_before",counters.dma_rx_read_before);cJSON_AddNumberToObject(d,"dma_rx_read_bits_after",counters.dma_rx_read_after);
        cJSON_AddBoolToObject(d,"dma_flush_core_reset",counters.dma_flush_core_reset);
        cJSON_AddNumberToObject(d,"dma_flush_nominal_clocks",counters.dma_flush_nominal_clocks);
        cJSON_AddNumberToObject(d,"dma_flush_ready_before",counters.dma_flush_ready_before);cJSON_AddNumberToObject(d,"dma_flush_ready_after",counters.dma_flush_ready_after);
        cJSON_AddNumberToObject(d,"dma_flush_clock_before",counters.dma_flush_clock_before);cJSON_AddNumberToObject(d,"dma_flush_clock_after",counters.dma_flush_clock_after);
        cJSON_AddBoolToObject(d,"dma_warmup_done",counters.dma_warmup_done);cJSON_AddNumberToObject(d,"dma_warmup_ms",counters.dma_warmup_us/1000.0);cJSON_AddNumberToObject(d,"dma_warmup_received_bytes",counters.dma_warmup_bytes);
        cJSON_AddNumberToObject(d,"dma_frames",counters.dma_frames);cJSON_AddNumberToObject(d,"dma_last_bytes",counters.dma_last_bytes);cJSON_AddNumberToObject(d,"dma_last_error",counters.dma_last_error);
        cJSON_AddNumberToObject(d,"link_codec_us",double(counters.codec_us));
        cJSON_AddNumberToObject(d,"link_tx_us",double(counters.tx_us));cJSON_AddNumberToObject(d,"link_ready_wait_us",double(counters.ready_wait_us));cJSON_AddNumberToObject(d,"link_rx_us",double(counters.rx_us));cJSON_AddNumberToObject(d,"link_turnaround_us",double(counters.turnaround_us));
        cJSON_AddNumberToObject(d,"link_command_us",double(counters.command_us));cJSON_AddNumberToObject(d,"link_row_us",double(counters.row_us));
        for(unsigned direction=0;direction<2;++direction) {
            const auto p=dock_gpu::periods(direction!=0);
            auto *period=cJSON_AddObjectToObject(d,direction?"rx_periods":"tx_periods");
            cJSON_AddNumberToObject(period,"intervals",p.intervals);cJSON_AddNumberToObject(period,"cpu_hz",p.cpu_hz);
            cJSON_AddBoolToObject(period,"extrema_available",p.extrema_available);
            cJSON_AddNumberToObject(period,"min_cycles",p.min_cycles);cJSON_AddNumberToObject(period,"max_cycles",p.max_cycles);cJSON_AddNumberToObject(period,"total_cycles",double(p.total_cycles));
            cJSON_AddStringToObject(period,"scope","CPU_observed_in_stream_rising_edges_not_scope_waveform");
            if(p.intervals && p.cpu_hz) {
                cJSON_AddNumberToObject(period,"mean_ns",double(p.total_cycles)*1e9/(double(p.intervals)*p.cpu_hz));
                if(p.extrema_available && p.min_cycles) cJSON_AddNumberToObject(period,"max_observed_hz",double(p.cpu_hz)/p.min_cycles);
                cJSON_AddNumberToObject(period,"mean_observed_hz",double(p.intervals)*p.cpu_hz/double(p.total_cycles));
            }
        }
    }
    return d;
}
bool integer(const cJSON *v,int low,int high) {
    return cJSON_IsNumber(v) && v->valuedouble>=low && v->valuedouble<=high && std::floor(v->valuedouble)==v->valuedouble;
}
cJSON *capture(const cJSON *req) {
    auto *scope=cJSON_GetObjectItemCaseSensitive(req,"scope");
    if(scope && (!cJSON_IsString(scope) || (std::strcmp(scope->valuestring,"ui") && std::strcmp(scope->valuestring,"viewport"))))
        return usb_api::error("invalid_argument","scope must be ui or viewport");
    bool ui=scope && !std::strcmp(scope->valuestring,"ui");
    bsp_display_lock(0);
    if(measuring || front<0 || (render_active && mode==Mode::FPGA)) { bsp_display_unlock(); return usb_api::error("busy","Capture requires a completed frame, no active benchmark, and idle FPGA rendering"); }
    int w=ui?lv_display_get_horizontal_resolution(nullptr):width;
    int h=ui?lv_display_get_vertical_resolution(nullptr):height;
    size_t bytes=w*h*2;
    auto *copy=static_cast<uint16_t *>(heap_caps_malloc(bytes,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
    Request captured=front_request;
    const unsigned captured_live_scale=fractal_live_scale;
    Mode captured_mode=front_mode;
    Raster captured_raster=front_raster;
    bool snapshot_ok=true;
    if(copy && ui) {
        lv_draw_buf_t draw{};
        snapshot_ok=lv_draw_buf_init(&draw,w,h,LV_COLOR_FORMAT_RGB565,w*2,copy,bytes)==LV_RESULT_OK;
        if(snapshot_ok) snapshot_ok=lv_snapshot_take_to_draw_buf(lv_screen_active(),LV_COLOR_FORMAT_RGB565,&draw)==LV_RESULT_OK;
    } else if(copy) std::memcpy(copy,buffers[front],bytes);
    bsp_display_unlock();
    if(!copy) return usb_api::error("no_memory","Frame allocation failed");
    if(!snapshot_ok) { free(copy); return usb_api::error("snapshot_failed","UI snapshot failed"); }
    size_t length=0,capacity=4*((bytes+2)/3)+1;
    auto *encoded=static_cast<unsigned char *>(heap_caps_malloc(capacity,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
    uint32_t hash=2166136261u;
    const auto *raw=reinterpret_cast<unsigned char *>(copy);
    for(size_t i=0;i<bytes;++i) hash=(hash^raw[i])*16777619u;
    int rc=encoded?mbedtls_base64_encode(encoded,capacity,&length,raw,bytes):-1;
    free(copy);
    if(rc) { free(encoded); return usb_api::error("no_memory","Encoding failed"); }
    auto *d=cJSON_CreateObject();
    cJSON_AddNumberToObject(d,"width",w); cJSON_AddNumberToObject(d,"height",h);
    cJSON_AddStringToObject(d,"scope",ui?"ui":"viewport");
    cJSON_AddStringToObject(d,"format","RGB565LE"); cJSON_AddNumberToObject(d,"fnv1a32",hash);
    cJSON_AddNumberToObject(d,"scene",int(captured.scene)); cJSON_AddNumberToObject(d,"load",captured.load);
    cJSON_AddStringToObject(d,"polygon_demo",polygon_demo_name(captured.polygon_demo));
    add_fractal_frame_provenance(d,captured);
    cJSON_AddNumberToObject(d,"fractal_live_scale",captured_live_scale);
    cJSON_AddNumberToObject(d,"frame",captured.frame); cJSON_AddNumberToObject(d,"part",captured.part);cJSON_AddNumberToObject(d,"effects",captured.effects);cJSON_AddBoolToObject(d,"near_faces_only",captured.near_faces_only);cJSON_AddStringToObject(d,"pixels_base64",reinterpret_cast<char *>(encoded));
    cJSON_AddStringToObject(d,"mode",captured_mode==Mode::CPU?"CPU":"FPGA");
    cJSON_AddStringToObject(d,"raster",raster_name(captured_raster));
    free(encoded); return usb_api::success(d);
}
cJSON *api_request(const cJSON *req) {
    const char *cmd=cJSON_GetObjectItemCaseSensitive(req,"cmd")->valuestring;
    if(!std::strcmp(cmd,"capture")) return capture(req);
    bsp_display_lock(0);
    cJSON *reply=nullptr;
    if(!std::strcmp(cmd,"info")) {
        auto *d=cJSON_CreateObject(); auto *scenes=cJSON_AddArrayToObject(d,"scenes");
        auto *demos=cJSON_AddArrayToObject(d,"polygon_demos");for(int i=0;i<4;++i)cJSON_AddItemToArray(demos,cJSON_CreateString(polygon_demo_name(PolygonDemo(i))));
        cJSON_AddStringToObject(d,"polygon_demo",polygon_demo_name(request.polygon_demo));
        cJSON_AddStringToObject(d,"polygon_benchmark_demo","selected");
        cJSON_AddStringToObject(d,"polygon_suite_demo","cubes");
        cJSON_AddNumberToObject(d,"polygon_live_tick_hz",PolygonLiveClock::tick_hz);
        cJSON_AddStringToObject(d,"polygon_live_tick_scope","LIVE non-Cubes Polygon pose ticks;not rendered FPS;STEP/BENCH/SUITE excluded");
        auto *scales=cJSON_AddArrayToObject(d,"fractal_live_scales");for(int scale:{1,2,4})cJSON_AddItemToArray(scales,cJSON_CreateNumber(scale));
        cJSON_AddNumberToObject(d,"fractal_live_scale",fractal_live_scale);
        cJSON_AddBoolToObject(d,"displayed_frame_valid",front>=0);
        if(front>=0) {add_fractal_frame_provenance(d,front_request);cJSON_AddNumberToObject(d,"displayed_scene",int(front_request.scene));cJSON_AddNumberToObject(d,"displayed_frame",front_request.frame);}
        cJSON_AddNumberToObject(d,"fractal_live_tick_hz",PolygonLiveClock::tick_hz);
        cJSON_AddStringToObject(d,"fractal_live_scope","Mandelbrot/Julia LIVE only;30 animation ticks/s,not rendered FPS;nearest expanded sampling");
        cJSON_AddNumberToObject(d,"fractal_benchmark_scale",1);cJSON_AddNumberToObject(d,"fractal_step_scale",1);
        cJSON_AddBoolToObject(d,"fractal_benchmark_live_motion",false);cJSON_AddBoolToObject(d,"fractal_step_live_motion",false);
        cJSON_AddStringToObject(d,"fractal_measurement_scope","STEP/BENCH/SUITE always full source resolution and live_motion=false;LIVE quality/motion does not alter benchmark results");
        for(int s=0;s<scene_count;++s) {
            auto *item=cJSON_CreateObject(); cJSON_AddNumberToObject(item,"id",s); cJSON_AddStringToObject(item,"name",name(Scene(s)));
            cJSON_AddBoolToObject(item,"cpu_integer",cpu_integer.available(Scene(s)));
            cJSON_AddBoolToObject(item,"cpu",cpu.available(Scene(s))); cJSON_AddBoolToObject(item,"fpga",fpga.available(Scene(s))); cJSON_AddItemToArray(scenes,item);
        }
        auto *rasters=cJSON_AddArrayToObject(d,"cpu_rasters");
        cJSON_AddItemToArray(rasters,cJSON_CreateString("legacy_float"));
        cJSON_AddItemToArray(rasters,cJSON_CreateString("integer_g0"));
        auto *app=esp_app_get_description(); esp_chip_info_t chip; esp_chip_info(&chip);
        cJSON_AddStringToObject(d,"project",app->project_name); cJSON_AddStringToObject(d,"version",app->version);
        cJSON_AddStringToObject(d,"idf",app->idf_ver); cJSON_AddStringToObject(d,"build_date",app->date); cJSON_AddStringToObject(d,"build_time",app->time);
        char digest[65]; for(int i=0;i<32;++i) std::snprintf(digest+i*2,3,"%02x",app->app_elf_sha256[i]);
        cJSON_AddStringToObject(d,"elf_sha256",digest);
#ifdef CONFIG_DOCK_GPU_TX8_EXPERIMENTAL
        cJSON_AddBoolToObject(d,"gpu_tx8_experimental",true);
#ifdef CONFIG_DOCK_GPU_TX_HIGH_RATES
        cJSON_AddBoolToObject(d,"gpu_tx_high_rates",true);
        cJSON_AddNumberToObject(d,"gpu_tx_high_rate_max_hz",40000000);
#endif
#else
        cJSON_AddBoolToObject(d,"gpu_tx8_experimental",false);
#endif
        cJSON_AddBoolToObject(d,"data_drive_available",dock_gpu::data_drive_available());
        cJSON_AddBoolToObject(d,"qualified_demo_profile",qualified_demo_profile);
        cJSON_AddNumberToObject(d,"chip_revision",chip.revision); cJSON_AddNumberToObject(d,"boot_id",boot_id);
        cJSON_AddNumberToObject(d,"width",width); cJSON_AddNumberToObject(d,"height",height);
        cJSON_AddStringToObject(d,"fractal_palette",fractal_palette_name());
    cJSON_AddBoolToObject(d,"visual_profile",visual_profile);
        cJSON_AddBoolToObject(d,"fractal_palette_capability_required",vivid_fractals);
        cJSON_AddBoolToObject(d,"all_scenes_negotiated",dock_gpu::all_scenes_negotiated());
        cJSON_AddBoolToObject(d,"frame_timing_enabled",dock_gpu::frame_timing());
        cJSON_AddBoolToObject(d,"frame_timing_negotiated",dock_gpu::frame_timing_negotiated());
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS && CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER && CONFIG_FREERTOS_RUN_TIME_COUNTER_TYPE_U64
        cJSON_AddBoolToObject(d,"task_runtime_us_available",true);
#else
        cJSON_AddBoolToObject(d,"task_runtime_us_available",false);
#endif
        cJSON_AddBoolToObject(d,"tx_observation_available",dock_gpu::tx_fast_pack_available());
        cJSON_AddBoolToObject(d,"tx_observation_enabled",dock_gpu::tx_observation());
        cJSON_AddBoolToObject(d,"tx_fast_pack_available",dock_gpu::tx_fast_pack_available());
        cJSON_AddBoolToObject(d,"tx_fast_pack_enabled",dock_gpu::tx_fast_pack());
#ifdef CONFIG_GPU_LAB_ALL_SCENES
        cJSON_AddBoolToObject(d,"all_scenes_compiled",true);
#else
        cJSON_AddBoolToObject(d,"all_scenes_compiled",false);
#endif
        cJSON_AddNumberToObject(d,"loads",load_count); cJSON_AddNumberToObject(d,"warmup_frames",warmup_frames); cJSON_AddNumberToObject(d,"sample_frames",sample_frames);
        cJSON_AddStringToObject(d,"fps_definition","software_pipeline_not_panel_scanout");
        cJSON_AddStringToObject(d,"capture_scope","viewport_or_ui");last_reset::add(d);
        cJSON_AddNumberToObject(d,"render_stack_free",uxTaskGetStackHighWaterMark(render_task_handle));
        cJSON_AddNumberToObject(d,"free_heap",heap_caps_get_free_size(MALLOC_CAP_8BIT));
        cJSON_AddNumberToObject(d,"free_internal_heap",heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));
        cJSON_AddNumberToObject(d,"largest_internal_heap_block",heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));
#if LV_USE_STDLIB_MALLOC == LV_STDLIB_BUILTIN
        lv_mem_monitor_t monitor{}; lv_mem_monitor(&monitor);
        cJSON_AddStringToObject(d,"ui_allocator","builtin");
        cJSON_AddNumberToObject(d,"ui_heap_total",monitor.total_size); cJSON_AddNumberToObject(d,"ui_heap_free",monitor.free_size);
#else
        cJSON_AddStringToObject(d,"ui_allocator","system");
        cJSON_AddNullToObject(d,"ui_heap_total"); cJSON_AddNullToObject(d,"ui_heap_free");
#endif
        reply=usb_api::success(d);
    } else if(!std::strcmp(cmd,"status")) reply=usb_api::success(state());
    else if(!std::strcmp(cmd,"link")) {
        const auto *a=cJSON_GetObjectItemCaseSensitive(req,"action");
        if(!cJSON_IsString(a)) reply=usb_api::error("invalid_argument","link action required");
        else if(!std::strcmp(a->valuestring,"status")) reply=usb_api::success(state());
        else if(!std::strcmp(a->valuestring,"steps")) { // milliseconds per picture (12 or 23 strips) since the last call
            auto *d=cJSON_CreateObject();const auto t=link_steps::totals;link_steps::clear=true;
            const double pictures=double(t.strips)/lab::strip::count_of(lab::strip::shift_now()),each=pictures?1/pictures:0,ms=each/1000.0;
            for(unsigned i=0;i<link_steps::count;++i)cJSON_AddNumberToObject(d,link_steps::names[i],double(t.clocks[i])*ms);
            cJSON_AddNumberToObject(d,"pictures",pictures);cJSON_AddNumberToObject(d,"list_bytes",double(t.list_bytes)*each);
            {const double c=ms/esp_rom_get_cpu_ticks_per_us();cJSON_AddNumberToObject(d,"poll",double(t.poll_clocks)*c);cJSON_AddNumberToObject(d,"take",double(t.take_clocks)*c);cJSON_AddNumberToObject(d,"search",double(t.search_clocks)*c);cJSON_AddNumberToObject(d,"polls",double(t.polls)*each);cJSON_AddNumberToObject(d,"blocks",double(t.blocks)*each);}
            cJSON_AddNumberToObject(d,"codec",double(t.codec_us)*ms);cJSON_AddNumberToObject(d,"packed_ahead",double(t.packed_ahead)*each);cJSON_AddNumberToObject(d,"reply_bytes",double(t.reply_bytes)*each);cJSON_AddNumberToObject(d,"device_ms",double(t.device_units)*each*64/54000.0);
            reply=usb_api::success(d);
        }
        else if(render_active || running || step_requested || sgfx::active()) reply=usb_api::error("busy","Pause rendering and wait before link control");
        else if(!std::strcmp(a->valuestring,"frame_runtime")) {
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS && CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER && CONFIG_FREERTOS_RUN_TIME_COUNTER_TYPE_U64
            const auto worker=dock_gpu::frame_batch_queue_runtime();
            TaskStatus_t producer{};
            if(render_task_handle)vTaskGetInfo(render_task_handle,&producer,pdFALSE,eInvalid);
            if(render_active || running || step_requested || dock_gpu::busy() || !render_task_handle || producer.eCurrentState!=eBlocked || !worker.available || !worker.idle)
                reply=usb_api::error("busy","Frame CPU counters require blocked render and transport tasks");
            else {
                auto *d=cJSON_CreateObject();cJSON_AddNumberToObject(d,"boot_id",boot_id);
                cJSON_AddNumberToObject(d,"producer_main_cpu_us",double(producer.ulRunTimeCounter));
                cJSON_AddNumberToObject(d,"worker_cpu_us",double(worker.worker_cpu_us));
                cJSON_AddBoolToObject(d,"worker_present",worker.present);
                cJSON_AddStringToObject(d,"scope","main_render_task_plus_queue_worker_between_idle_snapshots;includes_main_presentation_and_idle_housekeeping_and_attributable_ISR;excludes_USB_API_other_tasks;not_whole_chip_utilization");
                reply=usb_api::success(d);
            }
#else
            reply=usb_api::error("not_supported","ESP_TIMER U64 runtime statistics required");
#endif
        }
        else if(!std::strcmp(a->valuestring,"task_runtime")) {
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS && CONFIG_FREERTOS_USE_TRACE_FACILITY && CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER && CONFIG_FREERTOS_RUN_TIME_COUNTER_TYPE_U64
            // Boundary only: finish the previous running slice without spinning.
            vTaskDelay(1);
            TaskStatus_t task{};vTaskGetInfo(nullptr,&task,pdFALSE,eRunning);
            auto *d=cJSON_CreateObject();cJSON_AddNumberToObject(d,"boot_id",boot_id);
            cJSON_AddNumberToObject(d,"task_cpu_us",double(task.ulRunTimeCounter));
            cJSON_AddStringToObject(d,"task_name",task.pcTaskName);
            cJSON_AddStringToObject(d,"scope","API_task_only_including_USB_JSON_and_reference_generation;boundary_snapshot_overhead;not_worker_or_whole_chip");
            reply=usb_api::success(d);
#else
            reply=usb_api::error("not_supported","ESP_TIMER runtime statistics required");
#endif
        }
        else if(!std::strcmp(a->valuestring,"panel_compare")) {
            lv_area_t area;lv_obj_get_coords(image,&area);
            const long wrong=front<0 || render_active?-1:picture_out::compare(buffers[front],width,height,area);
            auto *d=cJSON_CreateObject();cJSON_AddNumberToObject(d,"wrong",double(wrong));cJSON_AddBoolToObject(d,"direct",lv_image_get_src(image)==&live_picture);
            reply=usb_api::success(d);
        }
        else if(!std::strcmp(a->valuestring,"arm")) reply=dock_gpu::arm()?usb_api::success(state()):usb_api::error("link_arm_failed",dock_gpu::error());
        else if(!std::strcmp(a->valuestring,"frame_timing")) {
            const auto *enabled=cJSON_GetObjectItemCaseSensitive(req,"enabled");
            if(!cJSON_IsBool(enabled)) reply=usb_api::error("invalid_argument","frame_timing enabled boolean required");
            else reply=dock_gpu::set_frame_timing(cJSON_IsTrue(enabled))?usb_api::success(state()):usb_api::error("frame_timing_failed",dock_gpu::error());
        }
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
        else if(!std::strcmp(a->valuestring,"tx_observation")) {
            const auto *enabled=cJSON_GetObjectItemCaseSensitive(req,"enabled");
            if(!cJSON_IsBool(enabled)) reply=usb_api::error("invalid_argument","tx_observation enabled boolean required");
            else reply=dock_gpu::set_tx_observation(cJSON_IsTrue(enabled))?usb_api::success(state()):usb_api::error("tx_observation_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"tx_fast_pack")) {
            const auto *enabled=cJSON_GetObjectItemCaseSensitive(req,"enabled");
            if(!cJSON_IsBool(enabled)) reply=usb_api::error("invalid_argument","tx_fast_pack enabled boolean required");
            else reply=dock_gpu::set_tx_fast_pack(cJSON_IsTrue(enabled))?usb_api::success(state()):usb_api::error("tx_fast_pack_failed",dock_gpu::error());
        }
#endif
        else if(!std::strcmp(a->valuestring,"disarm")) { dock_gpu::disarm();reply=usb_api::success(state()); }
#ifdef CONFIG_GPU_LAB_ALL_SCENES
        else if(!std::strcmp(a->valuestring,"raster2d_command")) {
            const auto *op=cJSON_GetObjectItemCaseSensitive(req,"opcode"),*value=cJSON_GetObjectItemCaseSensitive(req,"value");
            if(!integer(op,R2_NOP,FIRE_DRAW) || !integer(value,0,65535)) reply=usb_api::error("invalid_argument","raster2d opcode/value required");
            else {
                uint16_t observed=0;
                if(!dock_gpu::command(uint8_t(op->valueint),uint16_t(value->valueint),&observed)) reply=usb_api::error("raster2d_command_failed",dock_gpu::error());
                else {auto *s=state();cJSON_AddNumberToObject(s,"raster2d_result",observed);reply=usb_api::success(s);}
            }
        }
        else if(!std::strcmp(a->valuestring,"raster2d_batch")) {
            const auto *words=cJSON_GetObjectItemCaseSensitive(req,"words");
            const int count=cJSON_IsArray(words)?cJSON_GetArraySize(words):0;
            static uint16_t records[640];bool valid=count>=10 && count<=640 && count%10==0;
            if(valid) for(int i=0;i<count;++i) {
                const auto *word=cJSON_GetArrayItem(words,i);
                if(!integer(word,0,65535)) {valid=false;break;}
                records[i]=uint16_t(word->valueint);
            }
            if(!valid) reply=usb_api::error("invalid_argument","10..640 unsigned16 words in complete records required");
            else reply=dock_gpu::draw2d_batch(records,unsigned(count/10))?usb_api::success(state()):usb_api::error("raster2d_batch_failed",dock_gpu::error());
        }
#endif
        else if(!std::strcmp(a->valuestring,"tx_capture")) reply=dock_gpu::read_tx_capture()?usb_api::success(state()):usb_api::error("tx_capture_failed",dock_gpu::error());
        else if(!std::strcmp(a->valuestring,"edge_read")) {
            const auto *idx=cJSON_GetObjectItemCaseSensitive(req,"index");uint16_t value=0;
            if(!integer(idx,0,20)) reply=usb_api::error("invalid_argument","edge_read index 0..20 required (carrier track J image only; armed and idle)");
            else if(!dock_gpu::edge_read(uint8_t(idx->valueint),&value)) reply=usb_api::error("edge_read_failed",dock_gpu::error());
            else {auto *s=state();auto *e=cJSON_AddObjectToObject(s,"edge");cJSON_AddNumberToObject(e,"index",idx->valueint);cJSON_AddNumberToObject(e,"value",value);reply=usb_api::success(s);}
        }
        else if(!std::strcmp(a->valuestring,"edge_clear")) reply=dock_gpu::edge_clear()?usb_api::success(state()):usb_api::error("edge_clear_failed",dock_gpu::error());
        else if(!std::strcmp(a->valuestring,"tx_id_probe")) reply=dock_gpu::tx_id_probe()?usb_api::success(state()):usb_api::error("tx_id_probe_failed",dock_gpu::error());
        else if(!std::strcmp(a->valuestring,"stream_origin")) {
            const auto *origin=cJSON_GetObjectItemCaseSensitive(req,"origin");
            if(!cJSON_IsNumber(origin) || (origin->valuedouble!=0 && origin->valuedouble!=4294963200.0))reply=usb_api::error("invalid_argument","stream_origin origin0or4294963200 explicitdiagnostic only");
            else reply=dock_gpu::set_stream_origin(uint32_t(origin->valuedouble))?usb_api::success(state()):usb_api::error("stream_origin_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"tx_scope")) {
            const auto *scope=cJSON_GetObjectItemCaseSensitive(req,"scope");if(!cJSON_IsString(scope) || (std::strcmp(scope->valuestring,"all") && std::strcmp(scope->valuestring,"batch")))reply=usb_api::error("invalid_argument","tx_scope scope all|batch required");
            else reply=dock_gpu::set_tx_scope(!std::strcmp(scope->valuestring,"batch"))?usb_api::success(state()):usb_api::error("tx_scope_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"tx_route")) {
            const auto *route=cJSON_GetObjectItemCaseSensitive(req,"route");if(!cJSON_IsString(route) || (std::strcmp(route->valuestring,"fixed") && std::strcmp(route->valuestring,"restore")))reply=usb_api::error("invalid_argument","tx_route route fixed|restore required");
            else reply=dock_gpu::set_tx_route(!std::strcmp(route->valuestring,"fixed"))?usb_api::success(state()):usb_api::error("tx_route_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"tx_phase")) {
            const auto *phase=cJSON_GetObjectItemCaseSensitive(req,"phase");
            if(!cJSON_IsString(phase) || (std::strcmp(phase->valuestring,"negative") && std::strcmp(phase->valuestring,"positive")))reply=usb_api::error("invalid_argument","tx_phase phase negative|positive required");
            else reply=dock_gpu::set_tx_phase(!std::strcmp(phase->valuestring,"positive"))?usb_api::success(state()):usb_api::error("tx_phase_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"tx_mode")) {
            const auto *mode=cJSON_GetObjectItemCaseSensitive(req,"mode"),*frequency=cJSON_GetObjectItemCaseSensitive(req,"freq_hz");
            if(!cJSON_IsString(mode) || (std::strcmp(mode->valuestring,"gpio") && std::strcmp(mode->valuestring,"persistent_dma")) || !integer(frequency,500000,40000000))reply=usb_api::error("invalid_argument","tx_mode gpio|persistent_dma and explicit freq_hz required");
            else reply=dock_gpu::set_tx_mode(!std::strcmp(mode->valuestring,"persistent_dma"),uint32_t(frequency->valueint))?usb_api::success(state()):usb_api::error("tx_mode_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"rx_mode")) {
            const auto *mode=cJSON_GetObjectItemCaseSensitive(req,"mode");
            if(!cJSON_IsString(mode) || (std::strcmp(mode->valuestring,"finite") && std::strcmp(mode->valuestring,"continuous"))) reply=usb_api::error("invalid_argument","rx_mode mode must be finite or continuous");
            else reply=dock_gpu::set_dma_continuous(!std::strcmp(mode->valuestring,"continuous"))?usb_api::success(state()):usb_api::error("rx_mode_selection_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"dma_scope")) {
            const auto *scope=cJSON_GetObjectItemCaseSensitive(req,"scope");
            if(!cJSON_IsString(scope) || (std::strcmp(scope->valuestring,"bulk") && std::strcmp(scope->valuestring,"all"))) reply=usb_api::error("invalid_argument","dma_scope scope must be bulk or all");
            else reply=dock_gpu::set_dma_scope(!std::strcmp(scope->valuestring,"bulk"))?usb_api::success(state()):usb_api::error("dma_scope_selection_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"dma_opt")) {
            const auto *snapshot=cJSON_GetObjectItemCaseSensitive(req,"success_snapshot"),*view=cJSON_GetObjectItemCaseSensitive(req,"zero_copy_view"),*spin=cJSON_GetObjectItemCaseSensitive(req,"spin_us"),*reuse=cJSON_GetObjectItemCaseSensitive(req,"reuse_stream_crc");
            const bool snapshot_value=snapshot?cJSON_IsTrue(snapshot):dock_gpu::dma_optimize_success_snapshot();
            const bool view_value=view?cJSON_IsTrue(view):dock_gpu::dma_optimize_zero_copy_view();
            if((snapshot && !cJSON_IsBool(snapshot)) || (view && !cJSON_IsBool(view)) || (spin && !integer(spin,0,1000)) || (reuse && !cJSON_IsBool(reuse))) reply=usb_api::error("invalid_argument","dma_opt success_snapshot/zero_copy_view/reuse_stream_crc booleans and spin_us 0..1000 optional");
            else if(!dock_gpu::set_dma_optimize(snapshot_value,view_value,spin?uint32_t(spin->valueint):dock_gpu::dma_optimize_spin_budget_us())) reply=usb_api::error("dma_opt_failed",dock_gpu::error());
            else if(reuse && !dock_gpu::set_reuse_stream_crc(cJSON_IsTrue(reuse))) reply=usb_api::error("dma_opt_failed",dock_gpu::error());
            else reply=usb_api::success(state());
        }
        else if(!std::strcmp(a->valuestring,"crc_bench")) {
            const auto *count=cJSON_GetObjectItemCaseSensitive(req,"iterations");
            if(count && !integer(count,1,2000)) reply=usb_api::error("invalid_argument","crc_bench iterations 1..2000");
            else {
                dock_gpu::CrcBench bench;
                if(!dock_gpu::crc_bench(count?uint32_t(count->valueint):200,bench)) reply=usb_api::error("crc_bench_failed",dock_gpu::error());
                else {
                    // Reuse the status object so existing clients keep parsing; the benchmark rides in its own member.
                    cJSON *st=state();cJSON *b=cJSON_CreateObject();
                    cJSON_AddNumberToObject(b,"iterations",bench.iterations);cJSON_AddNumberToObject(b,"bytes_per_iteration",bench.bytes);
                    cJSON_AddNumberToObject(b,"bitwise_us",double(bench.bitwise_us));cJSON_AddNumberToObject(b,"one_table_us",double(bench.onetable_us));cJSON_AddNumberToObject(b,"slice8_us",double(bench.slice8_us));
                    cJSON_AddBoolToObject(b,"crc_equal",bench.equal);
                    cJSON_AddStringToObject(b,"scope","private_buffer_cpu_only_task_preemption_included_not_pad_or_dma");
                    cJSON_AddItemToObject(st,"crc_bench",b);reply=usb_api::success(st);
                }
            }
        }
        else if(!std::strcmp(a->valuestring,"data_drive")) {
            const auto *strength=cJSON_GetObjectItemCaseSensitive(req,"strength");
            if(!integer(strength,-1,3)) reply=usb_api::error("invalid_argument","data_drive strength -1..3 required; GFX diagnostic disarmed idle only");
            else reply=dock_gpu::set_data_drive(strength->valueint)?usb_api::success(state()):usb_api::error("data_drive_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"clock_drive")) {
            const auto *strength=cJSON_GetObjectItemCaseSensitive(req,"strength");
            if(!integer(strength,-1,3)) reply=usb_api::error("invalid_argument","clock_drive strength -1..3 required (-1 legacy CAP_0; 0..3 SDK enum for GPIO16 CLK only; disarmed and idle only)");
            else reply=dock_gpu::set_clock_drive(strength->valueint)?usb_api::success(state()):usb_api::error("clock_drive_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"tx_reset_policy")) {
            const auto *policy=cJSON_GetObjectItemCaseSensitive(req,"policy");
            if(!integer(policy,0,3)) reply=usb_api::error("invalid_argument","tx_reset_policy policy 0..3 required (0 stock; 1 skip core reset; 2 skip FIFO reset; 3 skip both; experimental)");
            else reply=dock_gpu::set_tx_reset_policy(uint32_t(policy->valueint))?usb_api::success(state()):usb_api::error("tx_reset_policy_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"tile_bins")) {
            const auto selected=cJSON_GetObjectItemCaseSensitive(req,"enabled");
            if(!cJSON_IsBool(selected)) reply=usb_api::error("invalid_argument","tile_bins enabled must be boolean");
            else reply=dock_gpu::set_tile_bins(cJSON_IsTrue(selected))?usb_api::success(state()):usb_api::error("tile_bins_selection_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"host_prefill")) {
            // Opt-in (default off): omit the redundant colour/depth pre-fill in the FPGA render path. Disarmed + idle only.
            const auto selected=cJSON_GetObjectItemCaseSensitive(req,"enabled");
            if(!cJSON_IsBool(selected)) reply=usb_api::error("invalid_argument","host_prefill enabled must be boolean");
            else reply=dock_gpu::set_host_prefill_skip(cJSON_IsTrue(selected))?usb_api::success(state()):usb_api::error("host_prefill_selection_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"model")) {
            // Resident-model polygon scene. Selects the integer-projection scene for BOTH the CPU
            // and the FPGA renderer and the MODEL_* transport; the FPGA image must answer MODEL_CAPS.
            // Disarmed + idle only. No fallback to TRI_BATCH if the image lacks MODEL_*.
            const auto selected=cJSON_GetObjectItemCaseSensitive(req,"enabled");
            if(!cJSON_IsBool(selected)) reply=usb_api::error("invalid_argument","model enabled must be boolean");
            else if(cJSON_IsTrue(selected)&&request.polygon_demo!=PolygonDemo::Cubes)reply=usb_api::error("model_demo_conflict","Resident model supports polygon_demo:cubes only");
            else if(!dock_gpu::set_model_mode(cJSON_IsTrue(selected))) reply=usb_api::error("model_selection_failed",dock_gpu::error());
            else {set_model_scene(cJSON_IsTrue(selected));reply=usb_api::success(state());}
        }
        else if(!std::strcmp(a->valuestring,"empty_tiles")) {
            const auto selected=cJSON_GetObjectItemCaseSensitive(req,"enabled");
            if(!cJSON_IsBool(selected)) reply=usb_api::error("invalid_argument","empty_tiles enabled must be boolean");
            else reply=dock_gpu::set_empty_tiles(cJSON_IsTrue(selected))?usb_api::success(state()):usb_api::error("empty_tiles_selection_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"polygon_queue")) {
            const auto selected=cJSON_GetObjectItemCaseSensitive(req,"enabled");
            if(!cJSON_IsBool(selected)) reply=usb_api::error("invalid_argument","polygon_queue enabled must be boolean");
            else reply=dock_gpu::set_frame_batch_queue(cJSON_IsTrue(selected))?usb_api::success(state()):usb_api::error("polygon_queue_selection_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"triangle_batch")) {
            const auto selected=cJSON_GetObjectItemCaseSensitive(req,"enabled");
            if(!cJSON_IsBool(selected)) reply=usb_api::error("invalid_argument","triangle_batch enabled must be boolean");
            else reply=dock_gpu::set_triangle_batch(cJSON_IsTrue(selected))?usb_api::success(state()):usb_api::error("triangle_batch_selection_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"readout")) {
            const auto *mode=cJSON_GetObjectItemCaseSensitive(req,"mode");
            if(!cJSON_IsString(mode) || (std::strcmp(mode->valuestring,"row") && std::strcmp(mode->valuestring,"tile"))) reply=usb_api::error("invalid_argument","readout mode must be row or tile");
            else reply=dock_gpu::set_readout_tile(!std::strcmp(mode->valuestring,"tile"))?usb_api::success(state()):usb_api::error("readout_selection_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"rx_input_phase"))reply=usb_api::error("retired_selector","Input-only override retired; use rx_sample_edge mode negative|positive");
        else if(!std::strcmp(a->valuestring,"rx_sample_edge")) {
            const auto *mode=cJSON_GetObjectItemCaseSensitive(req,"mode");if(!cJSON_IsString(mode) || (std::strcmp(mode->valuestring,"negative") && std::strcmp(mode->valuestring,"positive")))reply=usb_api::error("invalid_argument","rx_sample_edge mode negative|positive required");
            else reply=dock_gpu::set_dma_rx_sample_positive(!std::strcmp(mode->valuestring,"positive"))?usb_api::success(state()):usb_api::error("sample_edge_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"strip_compact")) {
            const auto *on=cJSON_GetObjectItemCaseSensitive(req,"on");
            if(!cJSON_IsBool(on))reply=usb_api::error("invalid_argument","strip_compact on true|false required");
            else {dock_gpu::set_strip_compact(cJSON_IsTrue(on));reply=usb_api::success(state());}
        }
        else if(!std::strcmp(a->valuestring,"ppa_burst")) {
            const auto *n=cJSON_GetObjectItemCaseSensitive(req,"bytes");const int bytes=cJSON_IsNumber(n)?n->valueint:0;
            if(bytes!=16 && bytes!=32 && bytes!=64 && bytes!=128)reply=usb_api::error("invalid_argument","ppa_burst bytes 16|32|64|128 required");
            else {picture_out::set_burst(unsigned(bytes));reply=usb_api::success(state());}
        }
        else if(!std::strcmp(a->valuestring,"tx_dma")) {
            const auto *n=cJSON_GetObjectItemCaseSensitive(req,"bytes"),*p=cJSON_GetObjectItemCaseSensitive(req,"priority");
            const int bytes=cJSON_IsNumber(n)?n->valueint:0,priority=cJSON_IsNumber(p)?p->valueint:-1;
            if((bytes!=16 && bytes!=32 && bytes!=64 && bytes!=128) || priority<0 || priority>5)reply=usb_api::error("invalid_argument","tx_dma bytes 16|32|64|128 priority 0..5 required");
            else {dock_dma_tx::set_dma(unsigned(bytes),unsigned(priority));reply=usb_api::success(state());}
        }
        else if(!std::strcmp(a->valuestring,"early_end")) {
            const auto *on=cJSON_GetObjectItemCaseSensitive(req,"on");
            if(!cJSON_IsBool(on))reply=usb_api::error("invalid_argument","early_end on true|false required");
            else {dock_dma_rx::set_early_end(cJSON_IsTrue(on));reply=usb_api::success(state());}
        }
        else if(!std::strcmp(a->valuestring,"band_check")) {
            const auto *on=cJSON_GetObjectItemCaseSensitive(req,"on");
            if(!cJSON_IsBool(on))reply=usb_api::error("invalid_argument","band_check on true|false required");
            else {dock_dma_rx::set_band_check(cJSON_IsTrue(on));reply=usb_api::success(state());}
        }
        else if(!std::strcmp(a->valuestring,"two_copies")) {
            const auto *on=cJSON_GetObjectItemCaseSensitive(req,"on");
            if(!cJSON_IsBool(on))reply=usb_api::error("invalid_argument","two_copies on true|false required");
            else {dock_dma_rx::set_two_copies(cJSON_IsTrue(on));reply=usb_api::success(state());}
        }
        else if(!std::strcmp(a->valuestring,"pack_ahead")) {
            const auto *on=cJSON_GetObjectItemCaseSensitive(req,"on");
            if(!cJSON_IsBool(on))reply=usb_api::error("invalid_argument","pack_ahead on true|false required");
            else {dock_gpu::set_pack_ahead(cJSON_IsTrue(on));reply=usb_api::success(state());}
        }
        else if(!std::strcmp(a->valuestring,"ready_sleep")) {
            const auto *on=cJSON_GetObjectItemCaseSensitive(req,"on");
            if(!cJSON_IsBool(on))reply=usb_api::error("invalid_argument","ready_sleep on true|false required");
            else {ready_sleep::select(cJSON_IsTrue(on));reply=usb_api::success(state());}
        }
        else if(!std::strcmp(a->valuestring,"strip_split")) {
            const auto *on=cJSON_GetObjectItemCaseSensitive(req,"on");
            if(!cJSON_IsBool(on))reply=usb_api::error("invalid_argument","strip_split on true|false required");
            else {dock_gpu::set_strip_split(cJSON_IsTrue(on));reply=usb_api::success(state());}
        }
        else if(!std::strcmp(a->valuestring,"strip_dma")) {
            const auto *on=cJSON_GetObjectItemCaseSensitive(req,"on"),*bus=cJSON_GetObjectItemCaseSensitive(req,"bus");
            const bool ahb=cJSON_IsString(bus) && !std::strcmp(bus->valuestring,"ahb"),axi=!bus || (cJSON_IsString(bus) && !std::strcmp(bus->valuestring,"axi"));
            if(!cJSON_IsBool(on) || !(ahb || axi))reply=usb_api::error("invalid_argument","strip_dma on true|false required, bus axi|ahb optional");
            else {const auto *first=cJSON_GetObjectItemCaseSensitive(req,"receive_priority");
                dock_dma_rx::set_receive_priority(cJSON_IsNumber(first) && first->valueint>=0 && first->valueint<=5?unsigned(first->valueint):5);
                const auto *turns=cJSON_GetObjectItemCaseSensitive(req,"turns");dock_dma_rx::set_bus_turns(!cJSON_IsFalse(turns));
                dock_dma_rx::set_strip_dma(cJSON_IsTrue(on),ahb);reply=usb_api::success(state());}
        }
        else if(!std::strcmp(a->valuestring,"strip_mode")) {
            const auto *on=cJSON_GetObjectItemCaseSensitive(req,"on");
            if(!cJSON_IsBool(on))reply=usb_api::error("invalid_argument","strip_mode on true|false required");
            else if(render_active || !dock_gpu::set_strip_mode(cJSON_IsTrue(on)))reply=usb_api::error("busy","strip_mode requires disarmed idle");
            else reply=usb_api::success(state());
        }
        else if(!std::strcmp(a->valuestring,"rx_header_close")) {
            const auto *on=cJSON_GetObjectItemCaseSensitive(req,"on");
            if(!cJSON_IsBool(on))reply=usb_api::error("invalid_argument","rx_header_close on true|false required");
            else if(dock_gpu::armed() || render_active)reply=usb_api::error("busy","rx_header_close requires disarmed idle");
            else {dock_dma_rx::set_header_close(cJSON_IsTrue(on));reply=usb_api::success(state());}
        }
        else if(!std::strcmp(a->valuestring,"stream_failure_dump")) {
            if(dock_gpu::armed() || render_active)reply=usb_api::error("busy","Failure dump requires disarmed idle");
            else {
                auto *d=cJSON_CreateObject();const bool available=dock_gpu::failed_stream_window_available();const auto total=dock_gpu::failed_stream_window_size();
                cJSON_AddBoolToObject(d,"available",available);cJSON_AddBoolToObject(d,"valid_response",false);cJSON_AddBoolToObject(d,"failed_transaction",available);cJSON_AddNumberToObject(d,"window_bytes",total);cJSON_AddNumberToObject(d,"window_capacity",dma_stream::window_bytes);cJSON_AddStringToObject(d,"scope","Last_failed_continuous_parser_observed_bytes;untrusted;persists_disarm;not_missing_queue_bytes;no_LINK_transaction_or_reconstruction");
                if(available){auto *raw=static_cast<uint8_t *>(std::malloc(dma_stream::window_bytes));auto *hex=static_cast<char *>(std::malloc(dma_stream::window_bytes*2+1));
                    if(!raw || !hex){std::free(raw);std::free(hex);cJSON_Delete(d);reply=usb_api::error("no_memory","Failure dump allocation failed");}
                    else {uint64_t begin=0;uint8_t q[8]{};const auto n=dock_gpu::copy_failed_stream_window(raw,dma_stream::window_bytes,&begin,q);char request_hex[17];for(unsigned k=0;k<8;k++)std::snprintf(request_hex+k*2,3,"%02x",q[k]);for(unsigned k=0;k<n;k++)std::snprintf(hex+k*2,3,"%02x",raw[k]);hex[n*2]=0;cJSON_AddStringToObject(d,"request_hex8",request_hex);cJSON_AddNumberToObject(d,"request_sequence",q[2]);cJSON_AddNumberToObject(d,"protocol_version",q[3]);cJSON_AddNumberToObject(d,"absolute_begin",double(begin));cJSON_AddNumberToObject(d,"absolute_end",double(begin+n));cJSON_AddNumberToObject(d,"copied_bytes",n);cJSON_AddBoolToObject(d,"truncated",n!=total);cJSON_AddStringToObject(d,"raw_hex",hex);std::free(raw);std::free(hex);reply=usb_api::success(d);}
                } else reply=usb_api::success(d);
            }
        }
        else if(!std::strcmp(a->valuestring,"dma_rx")) {
            const auto *frequency=cJSON_GetObjectItemCaseSensitive(req,"freq_hz");
            if(!integer(frequency,0,40000000)) reply=usb_api::error("invalid_argument","dma_rx requires explicit profile-supported integer frequency0..40000000");
            else reply=dock_gpu::set_dma_rx(uint32_t(frequency->valuedouble))?usb_api::success(state()):usb_api::error("dma_rx_selection_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"timing_ns") || (!std::strcmp(a->valuestring,"timing") && cJSON_GetObjectItemCaseSensitive(req,"half_ns"))) {
            const auto *half=cJSON_GetObjectItemCaseSensitive(req,"half_ns"),*setup=cJSON_GetObjectItemCaseSensitive(req,"setup_ns"),*guard=cJSON_GetObjectItemCaseSensitive(req,"guard_ns");
            const auto *transport=cJSON_GetObjectItemCaseSensitive(req,"transport");
            if(!integer(half,10,1000000) || !integer(setup,10,1000000) || !integer(guard,200,1000000) || (transport && (!cJSON_IsString(transport) || std::strcmp(transport->valuestring,"direct_gpio"))))
                reply=usb_api::error("invalid_argument","direct GPIO requires half_ns/setup_ns10..1000000,guard_ns200..1000000");
            else reply=dock_gpu::set_timing_ns({unsigned(half->valueint),unsigned(setup->valueint),unsigned(guard->valueint)})?usb_api::success(state()):usb_api::error("link_timing_failed",dock_gpu::error());
        }
        else if(!std::strcmp(a->valuestring,"timing")) {
            const auto *half=cJSON_GetObjectItemCaseSensitive(req,"half_us"),*setup=cJSON_GetObjectItemCaseSensitive(req,"setup_us"),*guard=cJSON_GetObjectItemCaseSensitive(req,"guard_us");
            if(!integer(half,1,1000) || !integer(setup,1,1000) || !integer(guard,2,10000)) reply=usb_api::error("invalid_argument","timing requires half_us/setup_us 1..1000,guard_us2..10000");
            else reply=dock_gpu::set_timing({unsigned(half->valueint),unsigned(setup->valueint),unsigned(guard->valueint)})?usb_api::success(state()):usb_api::error("link_timing_failed",dock_gpu::error());
        } else if(!std::strcmp(a->valuestring,"queued_triangle_probe")) {
            const auto *count=cJSON_GetObjectItemCaseSensitive(req,"count"),*merge=cJSON_GetObjectItemCaseSensitive(req,"coalesce");
            if(!integer(count,1,1024) || !cJSON_IsBool(merge))reply=usb_api::error("invalid_argument","queued_triangle_probe count1..1024 and boolean coalesce required");
            else {
                uint32_t token=generation.load();diagnostic_active=true;bsp_display_unlock();
                const bool ok=dock_gpu::queued_triangle_probe(count->valueint,cJSON_IsTrue(merge),[](void *p){return *static_cast<uint32_t *>(p)!=generation.load();},&token);
                bsp_display_lock(0);diagnostic_active=false;if(!ok)running=false;
                if(ok) {
                    auto *s=state();const auto q=dock_gpu::queued_probe_stats();auto *j=cJSON_AddObjectToObject(s,"queued_probe");
                    cJSON_AddNumberToObject(j,"records",q.records);cJSON_AddNumberToObject(j,"batches",q.batches);cJSON_AddNumberToObject(j,"max_batch",q.max_batch);cJSON_AddNumberToObject(j,"verified_words",q.verified_words);cJSON_AddNumberToObject(j,"completed_ticket",q.completed_ticket);cJSON_AddNumberToObject(j,"elapsed_us",double(q.elapsed_us));cJSON_AddBoolToObject(j,"coalesced",q.coalesced);
                    reply=usb_api::success(s);
                } else reply=usb_api::error("queued_probe_failed",dock_gpu::error());
            }
        } else if(!std::strcmp(a->valuestring,"tx_batch_probe")) {
            const auto *count=cJSON_GetObjectItemCaseSensitive(req,"count");
            if(!integer(count,1,64))reply=usb_api::error("invalid_argument","tx_batch_probe count1..64 required");
            else {uint32_t token=generation.load();diagnostic_active=true;bsp_display_unlock();
                const auto started=esp_timer_get_time();
                const bool ok=dock_gpu::tx_batch_probe(count->valueint,[](void *p){return *static_cast<uint32_t *>(p)!=generation.load();},&token);
                const auto elapsed=esp_timer_get_time()-started;
                bsp_display_lock(0);diagnostic_active=false;if(!ok)running=false;
                if(ok){auto *s=state();cJSON_AddNumberToObject(s,"tx_probe_wall_us",double(elapsed));reply=usb_api::success(s);}
                else reply=usb_api::error("tx_batch_probe_failed",dock_gpu::error());}
        } else if(!std::strcmp(a->valuestring,"tile_probe")) {
            const auto *count=cJSON_GetObjectItemCaseSensitive(req,"count");
            if(!integer(count,1,1000)) reply=usb_api::error("invalid_argument","tile_probe count1..1000 required");
            else {
                uint32_t token=generation.load();diagnostic_active=true;
                bsp_display_unlock();
                const bool ok=dock_gpu::tile_probe(count->valueint,[](void *p){return *static_cast<uint32_t *>(p)!=generation.load();},&token);
                bsp_display_lock(0);diagnostic_active=false;
                if(!ok) running=false;
                reply=ok?usb_api::success(state()):usb_api::error("tile_probe_failed",dock_gpu::error());
            }
        } else if(!std::strcmp(a->valuestring,"echo")) {
            const auto *count=cJSON_GetObjectItemCaseSensitive(req,"count");
            if(!integer(count,1,10000)) reply=usb_api::error("invalid_argument","echo count1..10000 required");
            else reply=dock_gpu::echo(count->valueint)?usb_api::success(state()):usb_api::error("link_echo_failed",dock_gpu::error());
        } else reply=usb_api::error("invalid_argument","link actions: status,arm,disarm,timing,timing_ns,dma_rx,dma_scope,dma_opt,clock_drive,tx_reset_policy,rx_mode,tx_mode,tx_phase,tx_capture,tx_id_probe,edge_read,edge_clear,tx_batch_probe,tile_probe,readout,triangle_batch,model,empty_tiles,tile_bins,host_prefill,echo");
    } else if(!std::strcmp(cmd,"step")) {
        if(running || render_active || step_requested || measuring || sgfx::active()) reply=usb_api::error("busy","Pause before requesting one frame");
        else if(!available(mode,raster,request.scene)) reply=usb_api::error("unavailable","Selected backend unavailable");
        else { step_requested=true;last_step_error="none";reply=usb_api::success(state()); }
    } else if(!std::strcmp(cmd,"set")) {
        const auto *s=cJSON_GetObjectItemCaseSensitive(req,"scene"),*l=cJSON_GetObjectItemCaseSensitive(req,"load");
        const auto *m=cJSON_GetObjectItemCaseSensitive(req,"mode"),*r=cJSON_GetObjectItemCaseSensitive(req,"running");
        const auto *flavor=cJSON_GetObjectItemCaseSensitive(req,"raster");
        const auto *frame=cJSON_GetObjectItemCaseSensitive(req,"frame");
        const auto *demo=cJSON_GetObjectItemCaseSensitive(req,"polygon_demo");
        const auto *live_scale=cJSON_GetObjectItemCaseSensitive(req,"fractal_live_scale");
        const auto *deep=cJSON_GetObjectItemCaseSensitive(req,"fractal_deep");
        bool invalid=(deep && !cJSON_IsBool(deep)) || (live_scale && (!cJSON_IsNumber(live_scale) || !fractal_live_scale_number_valid(live_scale->valuedouble))) || (demo && (!cJSON_IsString(demo) || !parse_polygon_demo(demo->valuestring))) || (frame && !integer(frame,0,2147483647)) || (s && !integer(s,0,scene_count-1)) || (l && !integer(l,0,load_count-1)) || (r && !cJSON_IsBool(r)) ||
           (m && (!cJSON_IsString(m) || (std::strcmp(m->valuestring,"CPU") && std::strcmp(m->valuestring,"FPGA")))) ||
           (flavor && (!cJSON_IsString(flavor) || (std::strcmp(flavor->valuestring,"legacy_float") && std::strcmp(flavor->valuestring,"integer_g0"))));
        if(invalid) reply=usb_api::error("invalid_argument","Invalid scene, load, mode, raster, running, polygon_demo, fractal_live_scale or fractal_deep");
        else {
            SelectionPatch patch;
            if(s) patch.scene=s->valueint;
            if(l) patch.load=l->valueint;
            if(m) patch.mode=!std::strcmp(m->valuestring,"FPGA")?Mode::FPGA:Mode::CPU;
            if(flavor) patch.raster=!std::strcmp(flavor->valuestring,"integer_g0")?Raster::IntegerG0:Raster::Legacy;
            if(r) patch.running=cJSON_IsTrue(r);
            if(demo) patch.polygon_demo=*parse_polygon_demo(demo->valuestring);
            const bool model_conflict=model_scene_enabled()&&patch.polygon_demo&&*patch.polygon_demo!=PolygonDemo::Cubes;
            auto selected=model_conflict?SelectionError::Unavailable:configure(configuration,patch,available);
            if(selected!=SelectionError::None)
                reply=usb_api::error(selected==SelectionError::Unavailable?"unavailable":"invalid_argument","Invalid or unavailable scene/mode/raster selection");
            else {
                sgfx_slot=0;cancel();if(frame)live_flow_frame=0; if(live_scale) {fractal_live_scale=unsigned(live_scale->valueint);request.frame=0;} if(deep)fractal_deep=cJSON_IsTrue(deep); request.fractal_scale=1;request.fractal_live_motion=false; if(frame) request.frame=uint32_t(frame->valuedouble);refresh_chart(); say(running?"USB / LIVE":"USB / PAUSED");
                reply=usb_api::success(state());
            }
        }
    } else if(!std::strcmp(cmd,"bench") || !std::strcmp(cmd,"suite")) {
        if(measuring) reply=usb_api::error("busy","Measurement already active");
        else if(!begin_measurement(!std::strcmp(cmd,"suite"))) reply=usb_api::error("unavailable","No available benchmark cases");
        else { refresh_chart(); reply=usb_api::success(state()); }
    } else if(!std::strcmp(cmd,"effects")) { // LIVE looks of the city and the stage demos (Request::effects)
        const struct {const char *key;uint8_t bit;bool inverted;} keys[]={{"shadows",Request::shadows,false},{"moving_light",Request::moving_light,false},
            {"fog",Request::without_fog,true},{"reflections",Request::without_reflections,true}};
        uint8_t bits=live_effects;bool wrong=false,stills=still_effects;
        for(const auto &k:keys)if(const auto *v=cJSON_GetObjectItemCaseSensitive(req,k.key)) {
            if(!cJSON_IsBool(v)) {wrong=true;break;}
            bits=uint8_t(cJSON_IsTrue(v)!=k.inverted?bits|k.bit:bits&~k.bit);
        }
        if(const auto *v=cJSON_GetObjectItemCaseSensitive(req,"stills")) {wrong=wrong || !cJSON_IsBool(v);stills=cJSON_IsTrue(v);}
        if(wrong)reply=usb_api::error("invalid_argument","effects: shadows, moving_light, fog, reflections, stills: true|false");
        else {live_effects=bits;still_effects=stills;refresh_menu();reply=usb_api::success(state());}
    } else if(!std::strcmp(cmd,"overlay")) { // trial: kind none|flat|texture|mixed, sprites 1..16 (four are one screen), early, gpu true|false, cpu_strips 0..12, heavy
        const auto *k=cJSON_GetObjectItemCaseSensitive(req,"kind"),*n=cJSON_GetObjectItemCaseSensitive(req,"sprites"),*e=cJSON_GetObjectItemCaseSensitive(req,"early");
        const char *v=cJSON_IsString(k)?k->valuestring:"";using cpu_overlay::Kind;
        const bool none=!std::strcmp(v,"none"),flat=!std::strcmp(v,"flat"),texture=!std::strcmp(v,"texture"),mixed=!std::strcmp(v,"mixed");
        const auto *g=cJSON_GetObjectItemCaseSensitive(req,"gpu"),*c=cJSON_GetObjectItemCaseSensitive(req,"cpu_strips"),*h=cJSON_GetObjectItemCaseSensitive(req,"heavy");
        if((g && !cJSON_IsBool(g)) || (h && !cJSON_IsBool(h)) || (c && !integer(c,0,12)) || !(none || flat || texture || mixed) || (n && !integer(n,1,cpu_overlay::most)) || (e && !cJSON_IsBool(e)))reply=usb_api::error("invalid_argument","overlay kind none|flat|texture|mixed, sprites 1..16, early, gpu, heavy true|false, cpu_strips 0..12");
        else {
            if((texture || mixed) && !overlay.texture) {
                overlay.texture=static_cast<cpu_overlay::Texel *>(heap_caps_malloc(sizeof(cpu_overlay::Texel)*cpu_overlay::side*cpu_overlay::side,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
                if(overlay.texture)cpu_overlay::make_texture(overlay.texture);
            }
            if((texture || mixed) && !overlay.texture)reply=usb_api::error("no_memory","overlay texture");
            else {overlay.kind=none?Kind::None:flat?Kind::Flat:mixed?Kind::Mixed:Kind::Texture;if(g)overlay.gpu=cJSON_IsTrue(g);if(c)overlay.cpu_strips=unsigned(c->valueint);if(h)overlay.heavy=cJSON_IsTrue(h);if(n)overlay.sprites=unsigned(n->valueint);if(e)overlay.early=cJSON_IsTrue(e);reply=usb_api::success(state());}
        }
    } else if(!std::strcmp(cmd,"cpu_drawer")) {
        const auto *which=cJSON_GetObjectItemCaseSensitive(req,"use");const char *v=cJSON_IsString(which)?which->valuestring:"";
        const bool known=!std::strcmp(v,"auto") || !std::strcmp(v,"fast") || !std::strcmp(v,"reference");
        if(known) {cpu_drawer=*v=='a'?CpuDrawer::Auto:*v=='f'?CpuDrawer::Fast:CpuDrawer::Reference;reply=usb_api::success(state());}
        else reply=usb_api::error("invalid_argument","cpu_drawer use auto|fast|reference");
    } else if(!std::strcmp(cmd,"press")) { // a button under the picture, as a finger would
        const auto *key=cJSON_GetObjectItemCaseSensitive(req,"key");
        if(!cJSON_IsNumber(key) || key->valuedouble!=key->valueint || key->valueint<0 || key->valueint>=menu_keys)reply=usb_api::error("invalid_argument","press key 0..6: scene, load, draw with, live, benchmark this, benchmark all, setup");
        else {lv_obj_send_event(menu_buttons[key->valueint].box,LV_EVENT_CLICKED,nullptr);reply=usb_api::success(state());}
    } else if(!std::strcmp(cmd,"sgfx")) {
        const auto *a=cJSON_GetObjectItemCaseSensitive(req,"action");
        const bool takes_over=cJSON_IsString(a) && (!std::strcmp(a->valuestring,"start") || !std::strcmp(a->valuestring,"compare"));
        if(takes_over && measuring) reply=usb_api::error("busy","Measurement active");
        else {
            // The lab demo pauses for good; stop, set or a button brings it back.
            if(takes_over)sgfx_slot=0;
            if(takes_over && (running || step_requested)) {cancel();running=false;continue_flow();}
            reply=sgfx::command(req);
            if(!reply)reply=usb_api::error("unavailable","Built without ShapoGFX (experiments/shapogfx)");
        }
    } else if(!std::strcmp(cmd,"stop")) {
        cancel(); running=false;continue_flow(); say("USB / PAUSED");refresh_chart(); reply=usb_api::success(state());
    } else if(!std::strcmp(cmd,"results")) {
        auto *d=cJSON_CreateObject(); auto *rows=cJSON_AddArrayToObject(d,"results");
        cJSON_AddNumberToObject(d,"boot_id",boot_id);
        for(int f=0;f<2;++f) for(int m=0;m<2;++m) for(int s=0;s<scene_count;++s) for(int l=0;l<load_count;++l) {
            const auto &r=result_for(f,m,s,l,request.polygon_demo); if(!r.valid) continue;
            auto *item=cJSON_CreateObject(); cJSON_AddStringToObject(item,"mode",m?"FPGA":"CPU");
            cJSON_AddNumberToObject(item,"scene",s); cJSON_AddNumberToObject(item,"load",l);
            if(s==int(Scene::Polygon))cJSON_AddStringToObject(item,"polygon_demo",polygon_demo_name(request.polygon_demo));
            cJSON_AddStringToObject(item,"raster",raster_name(Raster(f)));
            if(s==int(Scene::Mandelbrot)||s==int(Scene::Julia)) {
                cJSON_AddNumberToObject(item,"fractal_scale",1);cJSON_AddNumberToObject(item,"fractal_source_width",width);cJSON_AddNumberToObject(item,"fractal_source_height",height);
                cJSON_AddBoolToObject(item,"actualfractal_live_motion",false);
            }
            cJSON_AddNumberToObject(item,"run_id",s==int(Scene::Polygon)&&request.polygon_demo!=PolygonDemo::Cubes?polygon_result_runs[f][m][int(request.polygon_demo)][l]:result_runs[f][m][s][l]); cJSON_AddNumberToObject(item,"frames",r.frames);
            cJSON_AddNumberToObject(item,"render_mean_ms",r.render_ms); cJSON_AddNumberToObject(item,"render_p95_ms",r.p95_ms);
            cJSON_AddNumberToObject(item,"pipeline_mean_ms",r.pipeline_ms); cJSON_AddNumberToObject(item,"frame_fps",r.fps);
            cJSON_AddItemToArray(rows,item);
        }
        reply=usb_api::success(d);
    } else reply=usb_api::error("unknown_command","Use info, status, set, bench, suite, stop, results, capture");
    bsp_display_unlock(); return reply;
}
// Called by the renderer with the display locked; returns with it unlocked. The screen keeps
// answering, because the lock is free while the link is made. PC commands see render_active.
// Borrowed only while the CPU draws surfaces: the link needs the same internal memory to open.
// Both functions belong to the drawing task.
uint16_t *bands[2]{};int rows_of_bands=0;
void return_bands() {
    for(auto &b:bands) {heap_caps_free(b);b=nullptr;}
    rows_of_bands=0;
}
uint16_t *band_scratch(int core,int &band_rows) {
    int &rows=rows_of_bands;
    if(!rows) {
        // Internal memory if enough stays free for the link and the display, else the PSRAM.
        for(const int r:{16,8,4}) {
            const auto bytes=lab::fast_raster_bytes(r);
            if(heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_DMA)<2*bytes+36*1024)continue;
            for(auto &b:bands)b=static_cast<uint16_t *>(heap_caps_aligned_alloc(64,bytes,MALLOC_CAP_INTERNAL|MALLOC_CAP_DMA));
            if(bands[0] && bands[1]) {rows=r;break;}
            for(auto &b:bands) {heap_caps_free(b);b=nullptr;}
        }
        if(!rows) {
            for(auto &b:bands)if(!b)b=static_cast<uint16_t *>(heap_caps_aligned_alloc(64,lab::fast_raster_bytes(16),MALLOC_CAP_SPIRAM));
            if(!bands[0] || !bands[1]) {return_bands();return nullptr;}
            rows=16;
        }
    }
    band_rows=rows;return bands[core];
}
struct ScreenLink {
    link_profile::Rates rates() const {return {dock_gpu::tx_rate(),dock_gpu::dma_rx_frequency(),dock_gpu::dma_rx_sample_positive()};}
    bool set(const link_profile::Rates &r) const {
        return dock_gpu::set_tx_mode(true,r.send) && dock_gpu::set_dma_rx(r.receive) && dock_gpu::set_dma_rx_sample_positive(r.positive);
    }
    void disarm() const {dock_gpu::disarm();}
    bool arm() const {return dock_gpu::arm();}
} screen_link;
void connect_and_switch() {
    const bool only=link_only;const uint32_t token=generation;
    return_bands();sgfx::release(); // the DMA buffers need unbroken internal memory
    link_wanted=link_only=false;linking=render_active=true;refresh_chart();bsp_display_unlock();
    const bool linked=dock_gpu::armed() || link_profile::connect(screen_link);
    bsp_display_lock(0);linking=render_active=false;
    if(token==generation) { // else something else was chosen meanwhile
        const bool draws=linked && (sgfx_slot || available(Mode::FPGA,Raster::IntegerG0,request.scene));
        if(only)say(linked?"Link open":dock_gpu::error(),!linked);
        else if(draws) {
            cancel();mode=Mode::FPGA;raster=Raster::IntegerG0;request.frame=0;
            say("Drawing with the FPGA");
        } else {
            char text[160];
            if(linked)std::snprintf(text,sizeof text,"The FPGA cannot draw this scene / the CPU goes on");
            else std::snprintf(text,sizeof text,"FPGA not connected (%s) / the CPU goes on",dock_gpu::error());
            cancel();mode=Mode::CPU;
            say(text,true);
        }
        play_sgfx();
    }
    refresh_chart();bsp_display_unlock();
}
} // namespace
extern "C" void app_main() {
    last_reset::load();
    render_task_handle=xTaskGetCurrentTaskHandle();
    fast_cpu.both=two_cores::run;fast_cpu.scratch=band_scratch;
    dock_gpu::initialize();
#ifdef CONFIG_GPU_LAB_ALL_SCENES
    // The opt-in demo starts DISARMED with the qualified transfer profile.
    // LINK ARM still verifies the actual FPGA and warms the DMA session.
    const bool demo_profile_ready=dock_gpu::set_timing_ns({25,25,2000}) &&
        dock_gpu::set_dma_continuous(true) && dock_gpu::set_dma_scope(true) &&
        dock_gpu::set_dma_rx(qualified_demo_profile?16000000:5000000) && dock_gpu::set_readout_tile(true) &&
        dock_gpu::set_dma_rx_sample_positive(false) && dock_gpu::set_tx_scope(true) &&
        dock_gpu::set_tx_route(true) && dock_gpu::set_tx_phase(true) &&
        dock_gpu::set_tx_mode(true,qualified_demo_profile?20000000:8000000) && dock_gpu::set_triangle_batch(true)
#ifdef CONFIG_GPU_LAB_QUALIFIED_DEMO
        && dock_gpu::set_model_mode(false) && dock_gpu::set_tile_bins(true)
        && dock_gpu::set_empty_tiles(true) && dock_gpu::set_host_prefill_skip(true)
        && dock_gpu::set_clock_drive(3) && dock_gpu::set_data_drive(3)
        && dock_gpu::set_tx_fast_pack(true) && dock_gpu::set_frame_timing(true)
        && dock_gpu::set_frame_batch_queue(true)
#endif
        ;
    if(!demo_profile_ready) {dock_gpu::disarm();std::printf("GPU LAB demo profile failed: %s\n",dock_gpu::error());}
#endif
    boot_id=esp_random();
    // Whole cache lines, so that a DMA may write them (strip_dma.hpp).
    for(auto &b:buffers) b=static_cast<uint16_t *>(heap_caps_aligned_alloc(64,width*height*2,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
    depth=static_cast<uint16_t *>(heap_caps_malloc(width*height*2,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
    if(!buffers[0] || !buffers[1] || !buffers[2] || !depth) { std::printf("GPU LAB: PSRAM allocation failed\n"); abort(); }
    auto *display=bsp_display_start();
    if(!display) abort();
    bsp_display_lock(0);
    bsp_display_rotate(display,LV_DISPLAY_ROTATION_90);
    for(int i=0;i<3;++i) {
        descriptors[i].header.magic=LV_IMAGE_HEADER_MAGIC;
        descriptors[i].header.cf=LV_COLOR_FORMAT_RGB565;
        descriptors[i].header.w=width; descriptors[i].header.h=height;
        descriptors[i].header.stride=width*2;
        descriptors[i].data_size=width*height*2;
        descriptors[i].data=reinterpret_cast<const uint8_t *>(buffers[i]);
    }
    create_ui();
#ifdef CONFIG_GPU_LAB_ALL_SCENES
    if(!demo_profile_ready) say(dock_gpu::error());
#endif
    bsp_display_unlock(); bsp_display_backlight_on();
    usb_api::start(api_request);
    std::printf("BENCH_HEADER,schema,mode,raster,scene,load,width,height,frames,render_mean_ms,render_p95_ms,pipeline_mean_ms,frame_fps\n");
    std::printf("BENCH_VARIANT_HEADER,schema,mode,raster,polygon_demo,scene,load,width,height,frames,render_mean_ms,render_p95_ms,pipeline_mean_ms,frame_fps\n");
    int back=0;
    PolygonLiveClock polygon_live_clock,fractal_live_clock;static unsigned relink_streak=0;int64_t deep_shown=0;
    const auto present=[&](int index,const Request &shown,Mode shown_mode,Raster shown_raster) {
        show_drawer(shown_mode);
        lv_image_set_src(image,&descriptors[index]); lv_obj_invalidate(image);
        // Complete LVGL consumption before this buffer is recycled. This measures
        // software presentation, not panel scanout/VSYNC or physical LCD FPS.
        lv_refr_now(display);
        front=index; front_request=shown; front_mode=shown_mode; front_raster=shown_raster;
    };
    // The panel gets the picture from the PPA. LVGL only has to know the current buffer, for
    // the moments when it redraws the viewport itself (a press, a UI capture).
    const auto present_live=[&](int index,const Request &shown,Mode shown_mode,Raster shown_raster) {
        if(!picture_out::prepare(display)) {present(index,shown,shown_mode,shown_raster);return;}
        live_picture=descriptors[index];
        const bool drawer_changed=show_drawer(shown_mode);
        if(lv_image_get_src(image)!=&live_picture) {lv_image_set_src(image,&live_picture);lv_refr_now(display);}
        else {
            lv_area_t area;lv_obj_get_coords(image,&area);
            if(drawer_changed)lv_refr_now(display);
            if(!picture_out::show(buffers[index],width,height,area)) {present(index,shown,shown_mode,shown_raster);return;}
        }
        front=index; front_request=shown; front_mode=shown_mode; front_raster=shown_raster;
    };
    // Live strip demos overlap: while the link fills frame N, this task shows frame N-1
    // and computes the mesh of frame N+1.
    struct Ahead {
        decltype(present_live) &show;PolygonLiveClock &clock;
        uint32_t token=0;int waiting=-1,behind=-1;Request waiting_request,current,following;bool following_ready=false;Raster raster=Raster::Legacy;
    } ahead{present_live,polygon_live_clock};
    struct SgfxScreen {decltype(present_live) &show;} sgfx_screen{present_live};
    const sgfx::Host sgfx_host{buffers,depth,&front,&sgfx_screen,
        [](void *ctx,int index) {static_cast<SgfxScreen *>(ctx)->show(index,request,sgfx::by_fpga()?Mode::FPGA:Mode::CPU,raster);++completed_frames;if(sgfx_slot && running)shown_rate.shown(generation,esp_timer_get_time());},
        [](void *,const char *a,const char *b) {
            lv_label_set_text(metrics,a);lv_label_set_text(work_label,b);
            if(const double now=sgfx::rate();sgfx_slot && now>0) {sgfx_fps[int(mode)][sgfx_slot][request.load]=now;refresh_chart();}
        }};
    for(;;) {
        bsp_display_lock(0);
        if(fpga.sent_ahead() && (generation!=ahead.token || !running || measuring || step_requested || link_wanted || diagnostic_active.load() || sgfx::wanted())) {
            fpga.drop_ahead();render_active=false; // the link is idle again before anything else uses it
        }
        if(diagnostic_active.load()) {bsp_display_unlock();vTaskDelay(1);continue;}
        if(link_wanted) {connect_and_switch();continue;}
        if(!sgfx::active())sgfx::release();
        if(sgfx_slot && running && !sgfx::active()) { // turn() gave up
            running=false;stopped_by_failure=mode==Mode::FPGA;say(mode==Mode::FPGA?dock_gpu::error():"ShapoGFX stopped: out of memory",true);
            refresh_chart();bsp_display_unlock();continue;
        }
        if(sgfx::wanted()) {
            render_active=true;ahead.waiting=-1;ahead.following_ready=false;return_bands();bsp_display_unlock();
            sgfx::turn(sgfx_host);
            bsp_display_lock(0);render_active=false;bsp_display_unlock();continue;
        }
        Request next=request;
        uint32_t token=generation;
        const bool realtime_pose=running && !measuring && !step_requested &&
            uses_demo_mesh(next);
        const bool solved=running && !measuring && !step_requested && next.scene==Scene::Flow;
        // Cubes and wires: one step per picture, like the CPU's.
        const bool stepped=running && !measuring && !step_requested && (next.scene==Scene::Wire ||
            (next.scene==Scene::Polygon && next.polygon_demo==PolygonDemo::Cubes && !model_scene_enabled()));
        const bool overlapped=(realtime_pose || solved || stepped) && mode==Mode::FPGA && dock_gpu::strip_negotiated();
        if(!overlapped || ahead.token!=token) {ahead.waiting=-1;ahead.following_ready=false;ahead.token=token;}
        if(overlapped && ahead.following_ready)next=ahead.following;
        else {const auto pose=polygon_live_clock.pose(realtime_pose,token,next.frame,esp_timer_get_time());next.frame=pose.frame;next.part=pose.part;}
        const bool realtime_fractal=fractal_live_active(next.scene,running,measuring,step_requested);
        next.fractal_scale=uint8_t(fractal_live_request_scale(next.scene,running,measuring,step_requested,fractal_live_scale));
        next.fractal_live_motion=fractal_live_request_motion(next.scene,running,measuring,step_requested);
        next.frame=fractal_live_clock.frame(realtime_fractal,token,next.frame,esp_timer_get_time());
        next.fractal_deep=fractal_deep && realtime_fractal && next.scene==Scene::Mandelbrot && mode==Mode::CPU;
        if(next.fractal_deep)next.fractal_scale=2; // the size of its computed pictures
        deep_computing=next.fractal_deep;
        const bool live=running && !measuring && !step_requested;
        next.near_faces_only=live;next.effects=live || (still_effects && !measuring)?live_effects:0;
        ahead.following_ready=false;ahead.current=next;ahead.raster=raster;ahead.behind=overlapped && realtime_pose?(back+1)%3:-1;
        if(!overlapped)fpga.drop_ahead();
        fast_cpu.on=cpu_drawer==CpuDrawer::Fast || (cpu_drawer==CpuDrawer::Auto && live);
        const bool fast_picture=fast_cpu.on && live && mode==Mode::CPU && raster==Raster::IntegerG0 && next.scene==Scene::Polygon;
        const bool wire_picture=live && mode==Mode::CPU && next.scene==Scene::Wire;
        bool active=running || step_requested;
        if(!active || !fast_cpu.on || mode!=Mode::CPU || raster!=Raster::IntegerG0 || next.scene!=Scene::Polygon)return_bands();
        const bool single_step=step_requested;
        step_requested=false;render_active=active;
        Backend *backend=&backend_for(mode,raster);
        bsp_display_unlock();
        if(!active) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        struct CancelContext { uint32_t token; } cancel_context{token};
        fpga.set_cancel([](void *ctx) { auto *c=static_cast<CancelContext *>(ctx);return c->token!=generation.load(); },&cancel_context);
        if(overlapped)fpga.set_while_linked([](void *ctx) {
            auto &a=*static_cast<Ahead *>(ctx);const auto show_begin=esp_timer_get_time();
            if(a.waiting>=0) {
                bsp_display_lock(0);
                if(a.token==generation)a.show(a.waiting,a.waiting_request,Mode::FPGA,a.raster);
                bsp_display_unlock();a.waiting=-1;
            }
            const auto mesh_begin=esp_timer_get_time();host_times.show=uint32_t(mesh_begin-show_begin);
            if(a.token!=generation)return;
            a.following=a.current;// A solved flow takes a fixed number of steps per picture: chasing the clock would only
            // make a late picture later.
            const bool flow=a.current.scene==Scene::Flow;if(flow)live_flow_frame=a.current.frame+2;
            if(uses_demo_mesh(a.current)) {const auto pose=a.clock.pose(true,a.token,a.current.frame,esp_timer_get_time());a.following.frame=pose.frame;a.following.part=pose.part;}
            else a.following.frame=a.current.frame+(flow?2:1);
            a.following_ready=fpga.prepare(a.following);host_times.mesh=uint32_t(esp_timer_get_time()-mesh_begin);
            // Not into the picture on the screen, which is there until another was shown.
            if(a.following_ready && a.behind>=0 && a.behind!=front)fpga.send_ahead(buffers[a.behind]);
        },&ahead);
        else fpga.set_while_linked(nullptr,nullptr);
        dock_gpu::set_strip_tolerance(running && !measuring && !single_step);
        int64_t start=esp_timer_get_time(); Work work;
        bool ok;
        if(next.fractal_deep) {
            ok=start_deep_zoom();fractal_sample_work(next,work);
            deep_zoom.advance(float(start-deep_shown)*1e-6f);deep_shown=start;
            while(ok && token==generation && !deep_zoom.show(buffers[back]))vTaskDelay(1); // the very first picture
        } else {
            overlay_begin(next,mode==Mode::FPGA && dock_gpu::strip_mode(),buffers[back]);
            ok=backend->available(next.scene) && backend->render(next,{buffers[back],depth},work);
            if(ok)overlay_end(buffers[back]);else cpu_overlay::early.picture=nullptr;
        }
        int64_t rendered=esp_timer_get_time();
        if(ok && !next.fractal_deep && fractal_zooms(next)) { // Not into the picture on the screen.
            const int target=front>=0 && front!=back?3-front-back:(back+1)%3;
            struct Enlarging {const Request &request;const uint16_t *from;uint16_t *to;std::atomic<int> row{0};} enlarging{next,buffers[back],buffers[target]};
            two_cores::run([](void *c,int) {
                auto &e=*static_cast<Enlarging *>(c);constexpr int rows=12;
                for(int y;(y=e.row.fetch_add(rows))<height;)fractal_zoom_enlarge(e.request,e.from,e.to,y,std::min(height,y+rows));
            },&enlarging);
            back=target;
        }
        bsp_display_lock(0);
        if(token!=generation) { fpga.drop_ahead();render_active=false;bsp_display_unlock(); continue; }
        // A live demo survives a broken transfer: handshake again and draw the next frame.
        if(!ok && backend==&fpga && running && !measuring && !single_step && dock_gpu::strip_mode() && relink_streak<3) {
            bsp_display_unlock();
            std::snprintf(relink_cause,sizeof relink_cause,"%s / %s / %s",dock_gpu::error(),dock_dma_rx::stage(),dock_gpu::strip_refusal());
            const bool linked=dock_gpu::relink([] {return link_profile::again(screen_link,relink_streak);});++relink_streak;
            if(linked) {ahead.waiting=-1;vTaskDelay(1);continue;}
            bsp_display_lock(0);
        }
        if(ok)relink_streak=0;
        if(!ok) { render_active=false;last_step_error=backend==&fpga?(std::strcmp(dock_gpu::error(),"none")?dock_gpu::error():"gpu_render_failed"):"render_failed";cancel(); running=false;stopped_by_failure=true; say(backend==&fpga?"FPGA drawing failed. LIVE button: try again. DRAW WITH: use the CPU":"Drawing failed",true);refresh_chart(); bsp_display_unlock(); continue; }
        if(overlapped) {ahead.waiting=back;ahead.waiting_request=next;}
        else if(next.fractal_deep || fast_picture || wire_picture)present_live(back,next,mode,raster);
        else present(back,next,mode,raster);
        if(single_step) say("Single frame complete / PAUSED");
        bsp_display_unlock();
        vTaskDelay(1); // Scheduler fairness is included in pipeline time.
        int64_t done=esp_timer_get_time();
        double render_ms=(rendered-start)/1000.0, pipeline_ms=(done-start)/1000.0;
        bsp_display_lock(0);
        render_active=fpga.sent_ahead();
        if(token==generation) {
            ++completed_frames;
            if(next.frame!=last_pose.frame || next.part!=last_pose.part)++moved_frames;
            last_pose={next.frame,next.part};
            live_render_ms=render_ms; live_pipeline_ms=pipeline_ms; live_work=work;
            request.frame=next.frame+1;
            const bool new_rate=running && !measuring && !single_step && shown_rate.shown(token,done);
            if(const int demo=lineup_index(next);new_rate && demo>=0 && next.fractal_scale==1 && !next.fractal_deep) {
                live_fps[int(raster)][int(mode)][demo][next.load]=float(shown_rate.fps());refresh_chart();
            }
            if(measuring) {
                if(run_frame++>=warmup_frames) {
                    samples.add(render_ms,pipeline_ms);
                    run_link.add(work,mode==Mode::FPGA?dock_gpu::dma_rx_frequency():0);
                }
                char progress[100]; std::snprintf(progress,sizeof progress,"%s / %s / warmup %d + samples %u/%d",
                    suite?"BENCHMARK ALL":"BENCHMARK",title(request),warmup_frames,unsigned(samples.size()),sample_frames);
                say(progress);
                if(samples.size()==sample_frames) complete();
            }
            if(single_step || new_rate || (overlapped?completed_frames%10==0:mode==Mode::FPGA || next.frame%12==0)) {
                char text[180]; char rate_text[16]="--";if(shown_rate.fps()>0 && running && !measuring)fps_text(shown_rate.fps(),rate_text,sizeof rate_text);
                std::snprintf(text,sizeof text,"%s FPS shown | render %.2f ms | pipeline %.2f ms",rate_text,render_ms,pipeline_ms);
                lv_label_set_text(metrics,text);
                if(next.fractal_deep)
                    std::snprintf(text,sizeof text,"Perturbation / %.0f times closer / %s",std::exp2(double(deep_zoom.depth())),deep_zoom.zooming_in()?"one new picture per doubling":"back out: pictures already computed");
                else if(next.scene==Scene::Mandelbrot || next.scene==Scene::Julia)
                    std::snprintf(text,sizeof text,"Source %u x %u / scale %u / BENCH+STEP full / %lu iterations",unsigned(fractal_source_width(next)),unsigned(fractal_source_height(next)),unsigned(next.fractal_scale),(unsigned long)work.iterations);
                else std::snprintf(text,sizeof text,"Vertices %lu / lines %lu / triangles %lu / iterations %lu",
                    (unsigned long)work.vertices,(unsigned long)work.lines,(unsigned long)work.triangles,(unsigned long)work.iterations);
                if(mode==Mode::FPGA) {
                    LinkTotal link;link.add(work,dock_gpu::dma_rx_frequency());
                    char rates[sizeof text];if(link.text(rates,sizeof rates,"Link: "))std::memcpy(text,rates,sizeof text);
                }
                lv_label_set_text(work_label,text);
            }
        }
        bsp_display_unlock(); back=(back+1)%3;
    }
}
