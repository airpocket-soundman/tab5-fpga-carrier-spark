#include "tx_scope.hpp"
#include "queued_batch.hpp"
#include "dock_gpu.hpp"
#include "sdkconfig.h"
#include "driver/gpio.h"
#include "soc/gpio_struct.h"
#include "soc/gpio_sig_map.h"
#include "esp_rom_sys.h"
#include "crc32_fast.hpp"
#include "strip_scan.hpp"
#include "strip_share.hpp"
#include "strip_height.hpp"
#include "link_profile_steps.hpp"
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
#include "ready_sleep.hpp"
#endif
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "../bringup/tab5/main/link_protocol.h"
#include "../bringup/tab5/main/triangle_row.h"
#include "../bringup/tab5/main/triangle_batch.h"
#include "../bringup/tab5/main/triangle_model.h"
#include "../bringup/tab5/main/link_sync.h"
#include "fractal_reference.h"
#include "raster2d_protocol.h"
#include "frame_timing.h"
#include "tx_capture_meta.hpp"
#include "mem_xferx.hpp"
#include "../bringup/tab5/main/triangle_reference.h"
#include <algorithm>
#include <atomic>
#include <cstring>
#include <new>
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
#include "dock_dma_rx.hpp"
#include "dock_dma_tx.hpp"
#include "driver/parlio_tx.h"
#endif
#if defined(CONFIG_DOCK_MEM_PROBE_DMA) && !defined(CONFIG_DOCK_EXPERIMENTAL_DMA_RX)
#include "dock_dma_rx.hpp"
#include "dock_dma_tx.hpp"
#include "driver/parlio_tx.h"
#endif
#include "../bringup/tab5/main/fast_gpio.h"
#if defined(CONFIG_DOCK_EXPERIMENTAL_DIRECT_GPIO) && defined(CONFIG_IDF_TARGET_ESP32P4)
#define HAVE_FAST_GPIO 1
#else
#define HAVE_FAST_GPIO 0
#endif
namespace dock_gpu {
namespace {
constexpr int pins[8]={18,19,5,3,4,2,48,47};
constexpr gpio_num_t clk=GPIO_NUM_16,dir=GPIO_NUM_51,ready=GPIO_NUM_45;
std::atomic<bool> enabled{false},in_frame{false};
Timing delays;
TimingNs ns_delays;
bool use_direct=false,use_tile=false,use_batch=false,use_empty=false,use_bins=false,dma_bulk_only=true;
#ifdef CONFIG_GPU_LAB_HOST_PREFILL_SKIP
bool use_prefill_skip=true;
#else
bool use_prefill_skip=false;
#endif
uint32_t dma_frequency=0;
bool tx_batch_only=false,force_tx_probe=false;
bool tx_selected=false,tx_positive=false,arm_warming=false,arm_warm_verified=false;
TxCapture captured_tx;
uint32_t tx_frequency=1000000;
bool capability_probe=false,request_dma=false;
std::atomic<bool> scenes_confirmed{false};
bool strip_selected=true; // default on; negotiated at arm
std::atomic<bool> strip_confirmed{false};
char refusal[330]="none"; // of the last list without pixels that the device refused
const char *strip_failed_stage="none";uint32_t strip_failed_us=0,strip_failed_rows=0;
std::atomic<bool> strip_compact_confirmed{false},strip_compact_selected{true},strip_blend_confirmed{false};
bool use_frame_timing=false;
std::atomic<bool> frame_timing_confirmed{false};
std::atomic<bool> sync_confirmed{false},batch_confirmed{false},model_confirmed{false},model_loaded{false};
bool use_model=false;
Stats counters;
Trace last_trace;
uint8_t sequence;
std::atomic<const char *> last_error{"none"};
void pause(unsigned us) { esp_rom_delay_us(us); }
void guard_pause() {
#if HAVE_FAST_GPIO
    if(use_direct) { fast_gpio_guard_wait();return; }
#endif
    pause(delays.guard_us);
}
void setup_pause() {
#if HAVE_FAST_GPIO
    if(use_direct) { fast_gpio_setup_wait();return; }
#endif
    pause(delays.setup_us);
}
void clock(unsigned level) {
#if HAVE_FAST_GPIO
    if(use_direct) { fast_gpio_clock(level);return; }
#endif
    gpio_set_level(clk,level);
}
void direction(unsigned level) {
#if HAVE_FAST_GPIO
    if(use_direct) { fast_gpio_dir(level);return; }
#endif
    gpio_set_level(dir,level);
}
unsigned is_ready() {
#if HAVE_FAST_GPIO
    if(use_direct) return fast_gpio_ready();
#endif
    return unsigned(gpio_get_level(ready));
}
bool inputs() {
#ifdef CONFIG_DOCK_MEM_PROBE_DMA
    if(dock_dma_tx::mem_fixed_data_ready())return dock_dma_tx::set_managed_data_oe(false)==ESP_OK;
#endif
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(dock_dma_tx::fixed_data_ready())return dock_dma_tx::set_managed_data_oe(false)==ESP_OK;
#endif
#if HAVE_FAST_GPIO
    if(use_direct) {fast_gpio_data_input();return true;}
#endif
    for(int pin:pins)if(gpio_set_direction(gpio_num_t(pin),GPIO_MODE_INPUT)!=ESP_OK)return false;
    return true;
}
bool outputs() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(dock_dma_tx::fixed_data_ready())return dock_dma_tx::set_managed_data_oe(true)==ESP_OK;
#endif
#if HAVE_FAST_GPIO
    if(use_direct) {fast_gpio_data_output();fast_gpio_stream(false);return true;}
#endif
    for(int pin:pins)if(gpio_set_direction(gpio_num_t(pin),GPIO_MODE_OUTPUT)!=ESP_OK)return false;
    return true;
}
void begin_read() {
#if HAVE_FAST_GPIO
    if(use_direct) fast_gpio_stream(true);
#endif
}
void pulse() {
#if HAVE_FAST_GPIO
    if(use_direct) { fast_gpio_pulse();return; }
#endif
    clock(1);pause(delays.half_us);clock(0);pause(delays.half_us);
}
void write(uint8_t v) {
#if HAVE_FAST_GPIO
    if(use_direct) fast_gpio_write_data(v);
    else
#endif
    for(unsigned i=0;i<8;++i) gpio_set_level(gpio_num_t(pins[i]),(v>>i)&1);
    setup_pause();pulse();
}
uint8_t read() {
    uint8_t v=0;setup_pause();
#if HAVE_FAST_GPIO
    if(use_direct) v=fast_gpio_read_data();
    else
#endif
    for(unsigned i=0;i<8;++i) v|=gpio_get_level(gpio_num_t(pins[i]))<<i;
    pulse();return v;
}
bool read_bytes(uint8_t *out,unsigned count) {
#if HAVE_FAST_GPIO
    if(use_direct) return fast_gpio_read_burst(out,count);
#endif
    for(unsigned i=0;i<count;++i) { if(!is_ready()) return false;out[i]=read(); }
    return true;
}
bool read_response(uint8_t *out,unsigned count,const uint8_t q[8],const uint8_t **view=nullptr) {
    if(view) *view=nullptr;
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(request_dma) {
        static uint8_t raw[2176];const unsigned capture_bytes=count+16;
        counters.dma_sync_valid=false;
        auto result=dock_dma_rx::configure(dma_frequency,true);
        const bool entered_read=result==ESP_OK;
        const bool streaming=dock_dma_rx::continuous();
        const uint8_t *viewed=nullptr;const bool want_view=view && streaming && dock_dma_rx::optimize_options().zero_copy_view;
        if(entered_read) result=streaming?(want_view?dock_dma_rx::read_stream_view(&viewed,count,q):dock_dma_rx::read_stream(out,count,q)):dock_dma_rx::read(raw,capture_bytes);
        if(streaming) counters.codec_us+=dock_dma_rx::stream_codec_us();
        const auto phases=dock_dma_rx::phase_stats();
        const uint64_t times[]={phases.configure_us,phases.flush_us,phases.prepare_us,phases.enable_us,phases.soft_start_us,phases.receive_us,phases.wait_us,phases.stop_us,phases.cache_copy_us};
        for(unsigned i=0;i<9;i++) counters.dma_phase_us[i]=times[i];
        counters.dma_read_count=phases.read_count;counters.dma_allocation_count=phases.allocation_count;
        counters.dma_context_recreated=dock_dma_rx::last_context_recreated();counters.dma_recreate_us=dock_dma_rx::recreate_elapsed_us();
        counters.dma_last_flush_us=entered_read?dock_dma_rx::flush_elapsed_us():0;
        counters.dma_flush_total_us+=counters.dma_last_flush_us;
        counters.dma_group_exclusive_verified=dock_dma_rx::group_exclusive_verified();
        counters.dma_flush_apb_reset=dock_dma_rx::flush_apb_reset();
        counters.dma_rx_write_before=dock_dma_rx::rx_write_bits_before();counters.dma_rx_write_after=dock_dma_rx::rx_write_bits_after();
        counters.dma_rx_read_before=dock_dma_rx::rx_read_bits_before();counters.dma_rx_read_after=dock_dma_rx::rx_read_bits_after();
        counters.dma_flush_core_reset=dock_dma_rx::flush_core_reset();
        counters.dma_flush_nominal_clocks=dock_dma_rx::flush_clocks();
        counters.dma_flush_ready_before=dock_dma_rx::flush_ready_before();counters.dma_flush_ready_after=dock_dma_rx::flush_ready_after();
        counters.dma_flush_clock_before=dock_dma_rx::flush_clock_before();counters.dma_flush_clock_after=dock_dma_rx::flush_clock_after();
        counters.dma_warmup_done=dock_dma_rx::warmup_done();counters.dma_warmup_us=dock_dma_rx::warmup_elapsed_us();counters.dma_warmup_bytes=uint32_t(dock_dma_rx::warmup_received_bytes());
        counters.dma_last_bytes=uint32_t(dock_dma_rx::last_received_bytes());counters.dma_last_error=int32_t(result);
        if(result==ESP_OK && !streaming) {last_trace.response_bytes=std::min(capture_bytes,unsigned(sizeof(last_trace.response)));std::memcpy(last_trace.response,raw,last_trace.response_bytes);last_trace.response_total_bytes=capture_bytes;last_trace.response_truncated=capture_bytes>sizeof(last_trace.response);}
        else {last_trace.response_bytes=uint32_t(dock_dma_rx::copy_last_dma_snapshot(last_trace.response,sizeof(last_trace.response)));last_trace.response_total_bytes=counters.dma_last_bytes;last_trace.response_truncated=counters.dma_last_bytes>sizeof(last_trace.response);}
        last_trace.dma_burst_clocks=uint32_t(dock_dma_rx::burst_clocks());last_trace.dma_stage=dock_dma_rx::stage();last_trace.dma_rmt_done=dock_dma_rx::rmt_done();last_trace.dma_rx_done=dock_dma_rx::rx_done();
        last_trace.dma_ready_before_cleanup=dock_dma_rx::ready_before_cleanup();last_trace.dma_clock_before_cleanup=dock_dma_rx::clock_before_cleanup();last_trace.dma_snapshot_error=int(dock_dma_rx::snapshot_error());
        if(result!=ESP_OK) {last_error=esp_err_to_name(result);return false;}
        unsigned offset=0;
        const auto codec_begin=esp_timer_get_time();
        const bool valid=streaming?true:link_sync_unwrap(raw,capture_bytes,q,out,count,&offset);
        if(streaming && want_view) *view=viewed;
        if(streaming) offset=dock_dma_rx::stream_stats().last_match_offset;
        counters.codec_us+=esp_timer_get_time()-codec_begin;
        if(!valid) {counters.dma_last_error=ESP_ERR_INVALID_RESPONSE;last_error="dma_sync_frame_not_unique";return false;}
        ++counters.dma_frames;counters.dma_sync_valid=true;counters.dma_sync_offset=offset;counters.sync_prefix_bytes+=LINK_SYNC_PREFIX;
        counters.bytes+=LINK_SYNC_PREFIX;
        return true;
    }
#else
    (void)q;
#endif
    return read_bytes(out,count);
}
void write_bytes(const uint8_t *data,unsigned count) {
#if HAVE_FAST_GPIO
    if(use_direct) { fast_gpio_write_burst(data,count);return; }
#endif
    for(unsigned i=0;i<count;++i) write(data[i]);
}
bool wait(int level) {
    auto end=esp_timer_get_time()+100000;
    do { if(is_ready()==unsigned(level)) return true; pause(1); } while(esp_timer_get_time()<end);
    return false;
}
bool fail(const char *reason) { last_trace.failed=true;++counters.errors;last_error=reason;disarm();return false; }
constexpr unsigned model_pose_size_bytes=10+MODEL_POSE_BYTES,model_load_size_bytes=10+6*(MODEL_MAX_VERTICES+MODEL_MAX_TRIANGLES);
struct ModelRequest {const model_vertex_t *vertices=nullptr;unsigned vertex_count=0;const model_triangle_t *triangles=nullptr;unsigned triangle_count=0;const model_pose_t *pose=nullptr;};
constexpr uint8_t STRIP_LIST=0x42,STRIP_CAPS=0x43;
void pack_next_strip();
struct StripRequest {uint8_t *wire;unsigned count;bool pixels;}; // wire: 8 header bytes, list, 4 CRC bytes
bool start(uint8_t op,uint16_t value,uint8_t q[8],const uint16_t *batch_records=nullptr,unsigned batch_count=0,const ModelRequest *model=nullptr,const StripRequest *strip=nullptr) {
    if(!enabled.load()) return fail("not_armed");
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if((batch_records || strip || (model && model->pose)||(model && model->vertices)) && tx_selected && (capability_probe || arm_warming || !dock_dma_rx::warm_session()))return fail("batch_tx_session_not_idle");
#endif
    request_dma=dma_frequency!=0 && !capability_probe && (!dma_bulk_only || op==TRI_ROW || op==TILE_READ || (strip && strip->pixels));
    if(strip && !strip->pixels)request_dma=false;
    if(request_dma && !sync_confirmed) return fail("dma_sync_capability_required");
    const uint8_t wire_op=request_dma?uint8_t(op|LINK_SYNC_TAG):op;
    const auto codec_begin=esp_timer_get_time();
    link_make_request(q,wire_op,sequence++,value&255,value>>8);
    const uint8_t *wire=q;unsigned wire_bytes=8;
    if(batch_records){static EXT_RAM_BSS_ATTR uint8_t batch_wire[1290];wire_bytes=triangle_batch_encode(batch_wire,sizeof(batch_wire),q[2],request_dma,batch_records,batch_count);if(!wire_bytes)return fail("invalid_batch_probe_payload");
        if(op==R2_BATCH || op==R2_UPLOAD_BATCH) {
            std::memcpy(batch_wire,q,8);
            const uint16_t crc=link_crc16_extend(link_crc16(q,6),batch_wire+8,20*batch_count);
            batch_wire[wire_bytes-2]=uint8_t(crc);batch_wire[wire_bytes-1]=uint8_t(crc>>8);
        }
        wire=batch_wire;}
    bool list_by_dma=false; // then the CRC is made where the list is packed for the DMA
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    list_by_dma=strip && tx_policy::dma(tx_selected,capability_probe,arm_warming,tx_batch_only,true,force_tx_probe) && dock_dma_rx::warm_session();
#endif
    if(strip) {
        const unsigned end=8+2*strip->count;
        std::memcpy(strip->wire,q,8);
        if(!list_by_dma) {
            const uint32_t crc=crc32_fast::update(crc32_fast::update(0,q+2,1),strip->wire+8,2*strip->count);
            for(unsigned i=0;i<4;++i)strip->wire[end+i]=uint8_t(crc>>(8*i));
        }
        wire=strip->wire;wire_bytes=end+4;
    }
    if(model && model->pose){static EXT_RAM_BSS_ATTR uint8_t model_pose_wire[model_pose_size_bytes];wire_bytes=model_pose_encode(model_pose_wire,sizeof(model_pose_wire),q[2],request_dma,model->pose);if(!wire_bytes)return fail("invalid_model_pose_payload");wire=model_pose_wire;}
    else if(model){static EXT_RAM_BSS_ATTR uint8_t model_load_wire[model_load_size_bytes];wire_bytes=model_load_encode(model_load_wire,sizeof(model_load_wire),q[2],request_dma,model->vertices,model->vertex_count,model->triangles,model->triangle_count);if(!wire_bytes)return fail("invalid_model_load_payload");wire=model_load_wire;}
    counters.codec_us+=esp_timer_get_time()-codec_begin;
    std::memcpy(last_trace.request,q,sizeof(last_trace.request));last_trace.response_bytes=0;last_trace.response_total_bytes=0;last_trace.response_truncated=false;last_trace.failed=false;
    last_trace.dma_burst_clocks=0;last_trace.dma_stage="none";last_trace.dma_rmt_done=false;last_trace.dma_rx_done=false;last_trace.dma_ready_before_cleanup=-1;last_trace.dma_clock_before_cleanup=-1;last_trace.dma_snapshot_error=0;
    if(!wait(0)) return fail("ready_high_before_request");
    direction(0);guard_pause();
    const auto tx_begin=esp_timer_get_time();
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    const bool active_tx=tx_policy::dma(tx_selected,capability_probe,arm_warming,tx_batch_only,batch_records!=nullptr || strip || (model && (model->pose || model->vertices)),force_tx_probe);
    if(!active_tx && dock_dma_tx::prepare_gpio_request()!=ESP_OK)return fail("gpio_data_profile_guard_failed");
    if((!active_tx || !dock_dma_tx::fixed_route()) && !outputs())return fail("data_output_guard_failed");
#else
    if(!outputs())return fail("data_output_guard_failed");
#endif
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(active_tx && !dock_dma_rx::warm_session())return fail("persistent_tx_rx_session_not_idle");
    if(active_tx && dock_dma_rx::warm_session()) {
        const auto result=dock_dma_tx::configure(tx_frequency,tx_positive?dock_dma_tx::Phase::SamplePositive:dock_dma_tx::Phase::SampleNegative);
        if(result!=ESP_OK || (list_by_dma?dock_dma_tx::write_list(strip->wire,wire_bytes):dock_dma_tx::write(wire,wire_bytes))!=ESP_OK)return fail("persistent_tx_failed");
    } else
#endif
    {write_bytes(wire,wire_bytes);++counters.gpio_requests;counters.gpio_request_bytes+=wire_bytes;}
    const auto tx_done=esp_timer_get_time();counters.tx_us+=tx_done-tx_begin;
    counters.bytes+=wire_bytes;
    if(!inputs())return fail("data_input_guard_failed");
    guard_pause();
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(request_dma && dock_dma_rx::clock_idle_high()) {
        // The MASTER receive clock is physically idle HIGH. Prepare that level
        // while DIR remains zero and the completed FPGA reply suppresses RX
        // clocks, so the handoff adds no reply-advancing edge.
        const auto released=esp_timer_get_time();counters.turnaround_us+=released-tx_done;
        link_steps::mark(link_steps::TxRelease);
        if(strip)pack_next_strip(); // the device draws meanwhile
        if(strip) {ready_sleep::wait(1,released+100000);link_steps::until(link_steps::Ready,link_steps::interrupted.load());}
        const bool response_ready=wait(1);
        link_steps::mark(link_steps::ReadyWake);
        const auto ready_done=esp_timer_get_time();counters.ready_wait_us+=ready_done-released;
        if(!response_ready) return fail("response_timeout_before_dir");
        clock(1);pause(2);direction(1);pause(2);
        counters.turnaround_us+=esp_timer_get_time()-ready_done;
    } else
#endif
    {
        direction(1);guard_pause();
        const auto turnaround_done=esp_timer_get_time();counters.turnaround_us+=turnaround_done-tx_done;
        const bool response_ready=wait(1);
        counters.ready_wait_us+=esp_timer_get_time()-turnaround_done;
        if(!response_ready) return fail("response_timeout");
    }
    begin_read();
    return true;
}
void finish() { const auto begin=esp_timer_get_time();direction(0);guard_pause();counters.turnaround_us+=esp_timer_get_time()-begin; }
}
// GPIO16 (CLK) drive capability: -1 keeps the legacy GPIO_DRIVE_CAP_0, 0..3 selects
// that SDK enum value for CLK only. Default -1; data and DIR are never changed.
// The applied value is the readback after the set call, not a measured pad current.
static int8_t clock_drive_requested=-1;
static int8_t clock_drive_applied=-1;
static bool clock_drive_verified=true;
static uint32_t clock_drive_applies=0;
static void apply_clock_drive() {
    const gpio_drive_cap_t want=clock_drive_requested<0?GPIO_DRIVE_CAP_0:gpio_drive_cap_t(clock_drive_requested);
    ESP_ERROR_CHECK(gpio_set_drive_capability(clk,want));
    gpio_drive_cap_t got=GPIO_DRIVE_CAP_0;
    ESP_ERROR_CHECK(gpio_get_drive_capability(clk,&got));
    clock_drive_applied=int8_t(got);clock_drive_verified=(got==want);++clock_drive_applies;
}
bool set_clock_drive(int strength) {
    if(armed() || busy()) {last_error="clock_drive_requires_disarmed_idle";return false;}
    if(strength<-1 || strength>3) {last_error="clock_drive_invalid";return false;}
    clock_drive_requested=int8_t(strength);apply_clock_drive();
    if(!clock_drive_verified) {last_error="clock_drive_readback_mismatch";return false;}
    return true;
}
ClockDriveState clock_drive_state() {
    ClockDriveState state;state.requested=clock_drive_requested;state.applied=clock_drive_applied;
    gpio_drive_cap_t live=GPIO_DRIVE_CAP_0;state.live=gpio_get_drive_capability(clk,&live)==ESP_OK?int(live):-1;
    state.verified=clock_drive_verified;state.applies=clock_drive_applies;return state;
}
// GFX-only diagnostic; -1 preserves the legacy CAP_0 initialization.
static DataDriveState data_drive;
bool data_drive_available() {
#if defined(CONFIG_DOCK_EXPERIMENTAL_DMA_RX) && !defined(CONFIG_DOCK_MEM_PROBE)
    return true;
#else
    return false;
#endif
}
static bool apply_data_drive() {
    const auto want=gpio_drive_cap_t(data_drive.requested<0?0:data_drive.requested);
    data_drive.verified=true;data_drive.pad_unchanged=true;
    for(unsigned i=0;i<8;++i) {
        const auto pin=gpio_num_t(pins[i]);gpio_io_config_t before{},after{};
        const auto matrix=GPIO.func_out_sel_cfg[pin].val;
        if(gpio_get_io_config(pin,&before)!=ESP_OK || gpio_set_drive_capability(pin,want)!=ESP_OK || gpio_get_io_config(pin,&after)!=ESP_OK) {
            data_drive.verified=false;data_drive.pad_unchanged=false;continue;
        }
        data_drive.applied[i]=int(after.drv);
        const bool unchanged=before.fun_sel==after.fun_sel && before.sig_out==after.sig_out && before.pu==after.pu && before.pd==after.pd && before.ie==after.ie && before.oe==after.oe && before.oe_ctrl_by_periph==after.oe_ctrl_by_periph && before.oe_inv==after.oe_inv && before.od==after.od && before.slp_sel==after.slp_sel && matrix==GPIO.func_out_sel_cfg[pin].val;
        data_drive.pad_unchanged=data_drive.pad_unchanged && unchanged;
        data_drive.verified=data_drive.verified && after.drv==want && unchanged;
    }
    ++data_drive.applies;return data_drive.verified;
}
bool set_data_drive(int strength) {
    if(!data_drive_available()){last_error="data_drive_not_available";return false;}
    if(armed() || busy()){last_error="data_drive_requires_disarmed_idle";return false;}
    if(strength<-1 || strength>3){last_error="data_drive_invalid";return false;}
    data_drive.requested=strength;
    if(!apply_data_drive()){last_error="data_drive_readback_or_pad_mismatch";return false;}
    return true;
}
DataDriveState data_drive_state() {
    auto result=data_drive;result.available=data_drive_available();
    for(unsigned i=0;i<8;++i){gpio_drive_cap_t live;result.live[i]=gpio_get_drive_capability(gpio_num_t(pins[i]),&live)==ESP_OK?int(live):-1;}
    return result;
}
void initialize() {
    uint64_t mask=(1ULL<<clk)|(1ULL<<dir)|(1ULL<<ready);
    for(int pin:pins) mask|=1ULL<<pin;
    gpio_config_t cfg{};cfg.pin_bit_mask=mask;cfg.mode=GPIO_MODE_INPUT;cfg.pull_up_en=GPIO_PULLUP_DISABLE;cfg.pull_down_en=GPIO_PULLDOWN_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&cfg));
    for(int pin:pins) ESP_ERROR_CHECK(gpio_set_drive_capability(gpio_num_t(pin),GPIO_DRIVE_CAP_0));
    ESP_ERROR_CHECK(gpio_set_drive_capability(clk,GPIO_DRIVE_CAP_0));ESP_ERROR_CHECK(gpio_set_drive_capability(dir,GPIO_DRIVE_CAP_0));
    if(clock_drive_requested>=0) apply_clock_drive();
    if(data_drive_available()) apply_data_drive();
    enabled=false;
}
namespace { bool arm_here(); }
// Drivers attach their interrupts to the core that opens them. The strip reader on core 1
// polls its DMA; what still interrupts is kept away from it, on core 0.
bool arm() {
#ifdef ESP_PLATFORM
    constexpr BaseType_t link_core=0;
    if(xPortGetCoreID()!=link_core) {
        struct Call {TaskHandle_t caller;bool ok;} call{xTaskGetCurrentTaskHandle(),false};
        const auto run=[](void *arg) {auto &c=*static_cast<Call *>(arg);c.ok=arm_here();xTaskNotifyGive(c.caller);vTaskDelete(nullptr);};
        if(xTaskCreatePinnedToCore(run,"link_arm",8192,&call,5,nullptr,link_core)!=pdPASS) {last_error="arm_task_allocation_failed";return false;}
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);return call.ok;
    }
#endif
    return arm_here();
}
namespace {
bool arm_here() {
#ifndef CONFIG_DOCK_JUMPER_REVIEWED
    last_error="board_profile_unreviewed";return false;
#else
    if(in_frame.load()) { last_error="busy";return false; }
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(tx_selected && !dock_dma_rx::continuous()) {last_error="persistent_tx_requires_continuous_rx";return false;}
    if(dock_dma_rx::continuous() && !dma_stream::continuous_arm_allowed(dma_frequency,dma_bulk_only,use_tile)) {last_error=dma_stream::continuous_arm_error;return false;}
#endif
    const auto arm_begin=esp_timer_get_time();counters.arm_init_us=0;
    counters.arm_warmup_words=0;counters.arm_warmup_tiles=0;counters.arm_init_exchanges=0;counters.arm_init_bytes=0;
    const auto initial_exchanges=counters.exchanges,initial_bytes=counters.bytes;
    disarm();
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    dock_dma_rx::give_back_bands();
#endif
    initialize();strip_confirmed=false;strip_compact_confirmed=false;strip_blend_confirmed=false;
    if(clock_drive_requested>=0 && !clock_drive_verified) return fail("clock_drive_readback_mismatch");
    if(data_drive_available() && data_drive.requested>=0 && !data_drive.verified) return fail("data_drive_readback_or_pad_mismatch");
    clock(0);direction(0);gpio_set_direction(clk,GPIO_MODE_OUTPUT);gpio_set_direction(dir,GPIO_MODE_OUTPUT);
    vTaskDelay(pdMS_TO_TICKS(150));
    if(!wait(0)) return fail("ready_stuck_high");
    enabled=true;last_error="none";
    // Explicit, untagged GPIO capability negotiation precedes any DMA use.
    // This is not a retry or fallback after a failed DMA transaction.
    capability_probe=true;
    uint16_t id;
    if(!command(LINK_ID,0,&id)) {capability_probe=false;return false;}
    if(id!=0x5054) {capability_probe=false;return fail("identity_mismatch");}
    if(dma_frequency) {
        uint16_t capabilities;
        if(!command(LINK_CAPS,0,&capabilities)) {capability_probe=false;return false;}
        if(capabilities!=0x0108) {capability_probe=false;return fail("sync_prefix_capability_mismatch");}
        sync_confirmed=true;
    }
    if(use_tile) {
        uint16_t capabilities;
        if(!command(TILE_CAPS,0,&capabilities)) {capability_probe=false;last_error="tile_capability_probe_failed";return false;}
        if(capabilities!=0x0103) {capability_probe=false;return fail("tile_capability_mismatch");}
    }
    capability_probe=false;
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(dock_dma_rx::continuous()) {
        // Identical known-clear RX warmup for GPIO and DMA TX comparisons.
        // This is explicit ARM initialization, never a failed-transfer fallback.
        arm_warming=true;static EXT_RAM_BSS_ATTR uint16_t observed[1024];
        if(!command(TRI_CLEAR,0x0042))return false;
        for(unsigned plane=0;plane<2;plane++) {
            if(!tile(uint8_t(plane),observed))return false;
            const uint16_t expected=plane?0:0x0042;
            for(auto word:observed)if(word!=expected)return fail("arm_warmup_cpu_reference_mismatch");
        }
        arm_warming=false;arm_warm_verified=true;
        counters.arm_warmup_words=2048;counters.arm_warmup_tiles=2;
        if(tx_selected) {uint16_t identity=0;force_tx_probe=true;const bool identity_ok=command(LINK_ID,0,&identity);force_tx_probe=false;if(!identity_ok)return false;if(identity!=0x5054)return fail("arm_tx_identity_mismatch");}
    }
#endif
#ifdef CONFIG_GPU_LAB_ALL_SCENES
    uint16_t raster_caps=0,fire_caps=0;
    if(!command(R2_CAPS,0,&raster_caps) || raster_caps!=0x011f ||
       !command(FIRE_CAPS,0,&fire_caps) || fire_caps!=0x0101) return fail("all_scenes_capability_required");
    scenes_confirmed=true;
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    // Optional: a device without strips answers "unknown command" and keeps the tile path.
    // A strip row is 640 pixels.
    if(CONFIG_GPU_LAB_DEMO_WIDTH==640 && strip_selected && tx_selected && dma_frequency && dock_dma_rx::continuous()) {
        uint8_t q[8],r[8];
        if(!start(STRIP_CAPS,0,q) || !read_bytes(r,8)) return fail("strip_capability_probe_failed");
        finish();counters.bytes+=8;++counters.exchanges;
        if(link_validate_response(r,q)) {
            // Version 1: strips of 32 rows. Version 2: 16 rows.
            if(r[4]!=0x0c || (r[5]!=1 && r[5]!=2)) return fail("strip_capability_mismatch");
            lab::strip::row_shift=r[5]==2?4:5;strip_confirmed=true;}
        else if(r[0]!=0x5a || r[1]!=2 || r[2]!=q[2] || link_crc16(r,6)!=(r[6]|r[7]<<8)) return fail("strip_capability_mismatch");
        if(strip_confirmed.load()) {
            // Value 1 asks for the extensions. A device without any answers with an error status.
            if(!start(STRIP_CAPS,1,q) || !read_bytes(r,8)) return fail("strip_extension_probe_failed");
            finish();counters.bytes+=8;++counters.exchanges;
            if(r[0]!=0x5a || r[2]!=q[2] || link_crc16(r,6)!=(r[6]|r[7]<<8)) return fail("strip_extension_mismatch");
            strip_compact_confirmed=r[1]==0 && (r[4]&1);strip_blend_confirmed=r[1]==0 && (r[4]&2);
        }
    }
#endif
#endif
#ifdef CONFIG_GPU_LAB_FRAME_TIMING
    if(use_frame_timing) {
        uint16_t caps=0;
        if(!command(FRAME_TIMING_CAPS,0,&caps) || caps!=0x0120) return fail("frame_timing_capability_required");
        frame_timing_confirmed=true;
    }
#endif
    counters.arm_init_us=esp_timer_get_time()-arm_begin;
    counters.arm_init_exchanges=counters.exchanges-initial_exchanges;counters.arm_init_bytes=counters.bytes-initial_bytes;
    return true;
#endif
}
}
bool arm_mem() {
    if(armed() || busy() || dma_frequency || tx_selected || use_tile || use_batch) {
        last_error="mem_requires_disarmed_gpio_only";return false;
    }
    return arm(); // LINK_ID only: all GFX/TILE/DMA settings are disabled.
}
mem_wire::Reply mem_command(uint8_t op,uint16_t value) {
    if((op<0x50 || op>0x5c) && !mem_bw_op(op)){last_error="not_mem_opcode";return {};}
    uint8_t q[8],r[8];
    if(!start(op,value,q))return {};
    const auto t=esp_timer_get_time();
    if(!read_response(r,8,q)){fail("mem_short_response");return {};}
    counters.rx_us+=esp_timer_get_time()-t;
    finish();counters.bytes+=8;++counters.exchanges;
    std::memcpy(last_trace.response,r,8);last_trace.response_bytes=8;
    auto reply=mem_wire::decode(r,q);
    if(reply.kind==mem_wire::Kind::WireError)fail("mem_wire_crc_sequence_or_version");
    // CRC-valid device BUSY/NOTREADY/status does not imply a corrupt wire.
    return reply;
}
bool xfer_long(const uint8_t *req,unsigned req_len,uint8_t *resp,unsigned want,unsigned &received,bool &status_only) {
    received=0;status_only=false;
    if(!req||!resp||req_len<8||req_len>mem_xferx::MAX_REQUEST||want<8||want>mem_xferx::MAX_RESPONSE){last_error="xferx_bad_length";return false;}
    if(dma_frequency||tx_selected||use_tile||use_batch){last_error="mem_requires_disarmed_gpio_only";return false;}
    if(!enabled.load())return fail("not_armed");
    request_dma=false;
    std::memcpy(last_trace.request,req,sizeof(last_trace.request));last_trace.response_bytes=0;last_trace.response_total_bytes=0;last_trace.response_truncated=false;last_trace.failed=false;
    last_trace.dma_burst_clocks=0;last_trace.dma_stage="none";last_trace.dma_rmt_done=false;last_trace.dma_rx_done=false;last_trace.dma_ready_before_cleanup=-1;last_trace.dma_clock_before_cleanup=-1;last_trace.dma_snapshot_error=0;
    if(!wait(0))return fail("ready_high_before_request");
    direction(0);guard_pause();
    const auto tx_begin=esp_timer_get_time();
    if(!outputs())return fail("data_output_guard_failed");
    write_bytes(req,req_len);++counters.gpio_requests;counters.gpio_request_bytes+=req_len;
    const auto tx_done=esp_timer_get_time();counters.tx_us+=tx_done-tx_begin;counters.bytes+=req_len;
    if(!inputs())return fail("data_input_guard_failed"); // bus is an input before DIR changes
    guard_pause();direction(1);guard_pause();
    const auto turnaround_done=esp_timer_get_time();counters.turnaround_us+=turnaround_done-tx_done;
    const bool response_ready=wait(1);
    counters.ready_wait_us+=esp_timer_get_time()-turnaround_done;
    if(!response_ready)return fail("response_timeout");
    begin_read();
    const auto rx_begin=esp_timer_get_time();
    while(received<want) {
        if(!is_ready()){counters.rx_us+=esp_timer_get_time()-rx_begin;return fail("xferx_short_response");}
        resp[received++]=read();
        if((received==8||received==16)&&mem_xferx::status_only(resp,received)){status_only=true;break;}
    }
    counters.rx_us+=esp_timer_get_time()-rx_begin;
    finish();counters.bytes+=received;++counters.exchanges;
    last_trace.response_bytes=std::min(received,unsigned(sizeof(last_trace.response)));std::memcpy(last_trace.response,resp,last_trace.response_bytes);
    last_trace.response_total_bytes=received;last_trace.response_truncated=received>sizeof(last_trace.response);
    return true;
}
#ifdef CONFIG_DOCK_MEM_PROBE_DMA
bool xfer_long_dma(const uint8_t *req,unsigned req_len,uint8_t *resp,unsigned body_len,uint8_t *raw,uint32_t hz,const XferDmaOptions &opt,XferDmaInfo &info) {
    info=XferDmaInfo{};
    if(!mem_xferx::dma_guard_valid(opt.guard_us)||opt.margin<mem_xferx::DMA_CAPTURE_MARGIN||opt.margin>mem_xferx::DMA_MARGIN_MAX||opt.rx_delay_us>2000||opt.tx_preamble>4||opt.tx_settle_us>2000||req_len+opt.tx_preamble>mem_xferx::MAX_REQUEST){last_error="xferx_dma_bad_option";return false;}
    const uint32_t rx_hz=opt.rx_hz?opt.rx_hz:hz;
    const unsigned capture=body_len+opt.margin;
    if(!req||!resp||!raw||req_len<8||req_len>mem_xferx::MAX_REQUEST||body_len<8||body_len>mem_xferx::DMA_MAX_BODY||capture>dock_dma_rx::mem_capture_max){last_error="xferx_bad_length";return false;}
    if(!mem_xferx::dma_tx_hz_valid(hz)||!mem_xferx::dma_rx_hz_valid(rx_hz)){last_error="xferx_dma_bad_hz";return false;}
    if(!mem_xferx::tagged(req)){last_error="xferx_dma_requires_tagged_request";return false;}
    if(dma_frequency||tx_selected||use_tile||use_batch){last_error="mem_requires_disarmed_gpio_only";return false;}
    if(!enabled.load())return fail("not_armed");
    request_dma=false;
    const auto begin=esp_timer_get_time();
    auto dma_guard=[&](){const auto t=esp_timer_get_time();pause(opt.guard_us);info.guard_total_us+=esp_timer_get_time()-t;};
    auto release_rx=[&](){const auto t=esp_timer_get_time();dock_dma_rx::mem_capture_end();info.rx_release_us+=esp_timer_get_time()-t;};
    std::memcpy(last_trace.request,req,sizeof(last_trace.request));last_trace.response_bytes=0;last_trace.response_total_bytes=0;last_trace.response_truncated=false;last_trace.failed=false;
    last_trace.dma_burst_clocks=0;last_trace.dma_stage="none";last_trace.dma_rmt_done=false;last_trace.dma_rx_done=false;last_trace.dma_ready_before_cleanup=-1;last_trace.dma_clock_before_cleanup=-1;last_trace.dma_snapshot_error=0;
    // Same order as xfer_long: READY low, DIR=0, request, bus -> input, guard, READY wait, CLK high, DIR=1, response, DIR=0.
    if(!wait(0))return fail("ready_high_before_request");
    esp_err_t result=ESP_OK;
    if(!dock_dma_rx::set_sample_positive(opt.rx_positive)){return fail("xferx_dma_sample_edge_busy");}
    if(opt.rx_first) {
        // rx_first: the RX unit exists while the request is sent. The TX unit is deleted before the RX flush needs an exclusive group.
        const auto rx_config_begin=esp_timer_get_time();
        result=dock_dma_rx::mem_capture_begin(rx_hz,capture);
        info.rx_config_us=esp_timer_get_time()-rx_config_begin;
        if(result!=ESP_OK){info.rx_error=int(result);info.rx_stage=dock_dma_rx::stage();release_rx();info.total_us=esp_timer_get_time()-begin;return fail("xferx_dma_rx_config_failed");}
    }
    direction(0);dma_guard();
    const auto tx_begin=esp_timer_get_time();
    alignas(4) static uint8_t wire[mem_xferx::MAX_REQUEST];
    const uint8_t *tx_data=req;unsigned tx_len=req_len;
    if(opt.tx_preamble){std::memset(wire,0,opt.tx_preamble);std::memcpy(wire+opt.tx_preamble,req,req_len);tx_data=wire;tx_len=req_len+opt.tx_preamble;}
    if(opt.tx_settle_us)pause(opt.tx_settle_us); // CLK is a GPIO output LOW and DIR=0 here
    const auto tx_config_begin=esp_timer_get_time();
    result=dock_dma_tx::configure(hz,opt.tx_positive?dock_dma_tx::Phase::SamplePositive:dock_dma_tx::Phase::SampleNegative);
    info.tx_config_us=esp_timer_get_time()-tx_config_begin;
    if(result==ESP_OK){const auto t=esp_timer_get_time();result=dock_dma_tx::write_standalone(tx_data,tx_len);info.tx_transfer_us=esp_timer_get_time()-t;} // pads: data outputs only inside this call, CLK = GPIO LOW afterwards
    info.tx_error=int(result);info.tx_stage=dock_dma_tx::stage();info.tx_done=result==ESP_OK&&dock_dma_tx::last_transmit_done();
    {const auto t=esp_timer_get_time();dock_dma_tx::release_standalone();info.tx_release_us=esp_timer_get_time()-t;}
    if(opt.tx_settle_us)pause(opt.tx_settle_us);
    const auto tx_done=esp_timer_get_time();info.tx_us=tx_done-tx_begin;counters.tx_us+=info.tx_us;
    if(result!=ESP_OK){if(opt.rx_first)release_rx();info.total_us=tx_done-begin;return fail("xferx_dma_tx_failed");}
    ++counters.gpio_requests;counters.gpio_request_bytes+=tx_len;counters.bytes+=tx_len;
    const auto inputs_begin=esp_timer_get_time();const bool inputs_ok=inputs();info.inputs_us=esp_timer_get_time()-inputs_begin;
    if(!inputs_ok)return fail("data_input_guard_failed"); // bus is an input before DIR changes
    dma_guard();
    // The RX context (single delimiter of exactly `capture` bytes) is built while the device prepares its reply; DIR stays 0.
    if(!opt.rx_first) {
        const auto rx_config_begin=esp_timer_get_time();
        result=dock_dma_rx::mem_capture_begin(rx_hz,capture);
        info.rx_config_us=esp_timer_get_time()-rx_config_begin;
        if(result!=ESP_OK){info.rx_error=int(result);info.rx_stage=dock_dma_rx::stage();release_rx();info.total_us=esp_timer_get_time()-begin;return fail("xferx_dma_rx_config_failed");}
    }
    const auto ready_begin=esp_timer_get_time();
    const bool response_ready=wait(1);
    info.ready_wait_us=esp_timer_get_time()-ready_begin;counters.ready_wait_us+=info.ready_wait_us;
    if(!response_ready){info.rx_stage="not_started";release_rx();info.total_us=esp_timer_get_time()-begin;return fail("response_timeout_before_dir");}
    // The master receive clock idles HIGH: raise CLK while DIR=0 and READY=1, then DIR=1 (no reply-advancing edge).
    const auto turn_begin=esp_timer_get_time();
    clock(1);pause(2);direction(1);pause(2);
    // CPU probe of the bus right after DIR=1: if the device drives the reply this reads c3 (prefix) before any clock edge.
    info.ready_after_dir=int(is_ready());
    for(unsigned i=0;i<8;i++)info.bus_after_dir|=unsigned(gpio_get_level(gpio_num_t(pins[i])))<<i;
    if(opt.rx_delay_us)pause(opt.rx_delay_us);
    info.turnaround_us=esp_timer_get_time()-turn_begin;counters.turnaround_us+=info.turnaround_us;
    const auto rx_begin=esp_timer_get_time();
    size_t event_bytes=0;
    result=dock_dma_rx::mem_capture_read(raw,capture,&event_bytes);
    info.rx_us=esp_timer_get_time()-rx_begin;counters.rx_us+=info.rx_us;
    info.captured=unsigned(event_bytes);info.rx_error=int(result);info.rx_stage=dock_dma_rx::stage();info.rx_done=result==ESP_OK&&dock_dma_rx::rx_done();
    info.raw_len=capture;info.ready_after_rx=dock_dma_rx::ready_before_cleanup();
    const auto required_divider=dock_dma_clock::mem_experimental_divider(rx_hz);
    if(required_divider)info.rx_clock=dock_dma_rx::mem_clock_readback();
    release_rx();
    if(required_divider&&(!info.rx_clock.driver_verified||!info.rx_clock.restore_verified||info.rx_clock.source_hz!=160000000||info.rx_clock.integer!=required_divider||info.rx_clock.numerator||info.rx_clock.sdk_actual_hz!=rx_hz)) {
        info.total_us=esp_timer_get_time()-begin;return fail("xferx_dma_integer_readback_failed");
    }
    const auto unwrap_begin=esp_timer_get_time();
    if(opt.rx_invert)for(unsigned i=0;i<capture;i++)raw[i]=uint8_t(~raw[i]);
    if(result!=ESP_OK){info.total_us=esp_timer_get_time()-begin;return fail("xferx_dma_rx_failed");}
    unsigned offset=0;bool status_only=false;
    if(const char *why=mem_xferx::dma_unwrap(raw,capture,req,body_len,offset,status_only,opt.margin,req_len)){info.unwrap_copy_us=esp_timer_get_time()-unwrap_begin;info.total_us=esp_timer_get_time()-begin;return fail(why);}
    info.sync_offset=offset;info.status_only=status_only;info.received=status_only?8u:body_len;
    std::memcpy(resp,raw+offset,info.received);
    info.unwrap_copy_us=esp_timer_get_time()-unwrap_begin;
    const auto finish_begin=esp_timer_get_time();direction(0);dma_guard();info.finish_us=esp_timer_get_time()-finish_begin;
    counters.turnaround_us+=info.finish_us;counters.bytes+=info.received;++counters.exchanges;
    last_trace.response_bytes=std::min(info.received,unsigned(sizeof(last_trace.response)));std::memcpy(last_trace.response,resp,last_trace.response_bytes);
    last_trace.response_total_bytes=info.received;last_trace.response_truncated=info.received>sizeof(last_trace.response);
    info.total_us=esp_timer_get_time()-begin;
    return true;
}
#endif
void disarm() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    dock_dma_tx::shutdown();
    dock_dma_rx::shutdown();
#elif defined(CONFIG_DOCK_MEM_PROBE_DMA)
    dock_dma_tx::shutdown();
    dock_dma_rx::shutdown();
#endif
    arm_warming=false;arm_warm_verified=false;
    inputs();clock(0);direction(0);gpio_set_direction(clk,GPIO_MODE_INPUT);gpio_set_direction(dir,GPIO_MODE_INPUT);enabled=false;frame_timing_confirmed=false;scenes_confirmed=false;sync_confirmed=false;batch_confirmed=false;model_confirmed=false;model_loaded=false; }
bool armed() { return enabled.load(); }
bool all_scenes_negotiated() { return armed() && scenes_confirmed.load(); }
bool set_frame_timing(bool selected) {
    if(armed() || busy()) {last_error="frame_timing_requires_disarmed_idle";return false;}
#ifndef CONFIG_GPU_LAB_FRAME_TIMING
    if(selected) {last_error="frame_timing_not_compiled";return false;}
#endif
    use_frame_timing=selected;frame_timing_confirmed=false;return true;
}
bool frame_timing() {return use_frame_timing;}
bool frame_timing_negotiated() {return armed() && frame_timing_confirmed.load();}
bool tx_fast_pack_available() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return true;
#else
    return false;
#endif
}
bool set_tx_observation(bool selected) {
    if(armed() || busy()){last_error="tx_observation_requires_disarmed_idle";return false;}
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(dock_dma_tx::select_observation(selected)!=ESP_OK){last_error="tx_observation_resources_not_released";return false;}
    return true;
#else
    (void)selected;last_error="tx_observation_not_compiled";return false;
#endif
}
bool tx_observation(){
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_tx::observation_enabled();
#else
    return true;
#endif
}
bool set_tx_fast_pack(bool selected) {
    if(armed() || busy()) {last_error="tx_fast_pack_requires_disarmed_idle";return false;}
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(dock_dma_tx::select_gfx_fast_pack(selected)!=ESP_OK) {last_error="tx_fast_pack_resources_not_released";return false;}
    return true;
#else
    if(selected) {last_error="tx_fast_pack_not_compiled";return false;}
    return true;
#endif
}
bool tx_fast_pack() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_tx::gfx_fast_pack();
#else
    return false;
#endif
}
bool tx_fast_pack_observed() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_tx::gfx_pack_observed();
#else
    return false;
#endif
}
bool tx_fast_pack_actual() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_tx::gfx_fast_pack_actual();
#else
    return false;
#endif
}
const char *tx_fast_pack_path() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_tx::gfx_fast_pack_path();
#else
    return "unavailable";
#endif
}
bool busy() { return in_frame.load(); }
bool mem_display_transport_released() {
    if(busy()||dma_frequency||tx_selected||request_dma)return false;
#ifdef CONFIG_DOCK_MEM_PROBE_DMA
    if(!dock_dma_rx::mem_quiescent()||!dock_dma_tx::mem_quiescent())return false;
#endif
    return true;
}
MemDisplayIdleSnapshot mem_display_idle_snapshot() {
    MemDisplayIdleSnapshot result;
    result.output_enabled=uint64_t(GPIO.enable.val)|(uint64_t(GPIO.enable1.val)<<32);
    result.output_levels=uint64_t(GPIO.out.val)|(uint64_t(GPIO.out1.val)<<32);
    result.clock_matrix=GPIO.func_out_sel_cfg[clk].val;result.dir_matrix=GPIO.func_out_sel_cfg[dir].val;
    result.ready=is_ready();
    const uint64_t control_mask=(1ULL<<clk)|(1ULL<<dir);
    uint64_t data_mask=0;
    for(unsigned i=0;i<8;i++) {
        const auto pin=pins[i];data_mask|=1ULL<<pin;result.data_matrix[i]=GPIO.func_out_sel_cfg[pin].val;
        if(GPIO.func_out_sel_cfg[pin].out_sel!=SIG_GPIO_OUT_IDX||!GPIO.func_out_sel_cfg[pin].oen_sel||GPIO.func_out_sel_cfg[pin].oen_inv_sel)result.failure_mask|=1;
    }
    if(result.output_enabled&data_mask)result.failure_mask|=2;
    if((result.output_enabled&control_mask)!=control_mask)result.failure_mask|=4;
    if(result.output_levels&control_mask)result.failure_mask|=8;
    // Pinned P4 gpio_ll_matrix_out_default() installs GPIO source 256 with oen_sel=0;
    // that is the SDK's ordinary GPIO OUTPUT configuration. Explicit GPIO OE uses 1.
    // Both are accepted ONLY with source=GPIO, GPIO.enable=1 and both inversions clear.
    // No peripheral clock source or inverted output can pass; no pin configuration is changed here.
    if(GPIO.func_out_sel_cfg[clk].out_sel!=SIG_GPIO_OUT_IDX)result.failure_mask|=16;
    if(GPIO.func_out_sel_cfg[clk].out_inv_sel||GPIO.func_out_sel_cfg[clk].oen_inv_sel)result.failure_mask|=32;
    if(GPIO.func_out_sel_cfg[dir].out_sel!=SIG_GPIO_OUT_IDX)result.failure_mask|=64;
    if(GPIO.func_out_sel_cfg[dir].out_inv_sel||GPIO.func_out_sel_cfg[dir].oen_inv_sel)result.failure_mask|=128;
    if(result.ready)result.failure_mask|=256;
    // Input can be disabled on GPIO outputs. These are latch/routing checks, not physical CLK/DIR measurements.
    return result;
}
bool mem_display_pins_idle(){return mem_display_idle_snapshot().failure_mask==0;}

bool set_stream_origin(uint32_t origin) {
    if(armed() || busy()){last_error="stream_origin_requires_disarmed_idle";return false;}
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(dock_dma_rx::select_stream_origin(origin)!=ESP_OK){last_error="stream_origin_requires_closed_continuous_session";return false;}return true;
#else
    return origin==0;
#endif
}
uint32_t stream_origin(){
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::stream_origin();
#else
    return 0;
#endif
}
dock_dma_clock::Plan dma_rx_clock_plan(){
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::clock_plan(dma_frequency);
#else
    return {};
#endif
}
bool dma_rx_sample_positive() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::input_phase().positive;
#else
    return false;
#endif
}
bool set_dma_rx_sample_positive(bool value){if(armed() || busy()){last_error="sample_edge_requires_disarmed_idle";return false;}
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(!dock_dma_rx::set_sample_positive(value)){last_error="sample_edge_live_context";return false;}return true;
#else
    return !value;
#endif
}
dock_rx_phase::State dma_rx_input_phase(){
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::input_phase();
#else
    return {};
#endif
}
bool failed_stream_window_available(){
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::failed_stream_window_available();
#else
    return false;
#endif
}
std::size_t failed_stream_window_size(){
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::failed_stream_window_size();
#else
    return 0;
#endif
}
std::size_t copy_failed_stream_window(std::uint8_t *out,std::size_t size,std::uint64_t *begin,std::uint8_t *q){
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::copy_failed_stream_window(out,size,begin,q);
#else
    (void)out;(void)size;(void)begin;(void)q;return 0;
#endif
}
bool set_tx_scope(bool batch_only) {if(armed() || busy()){last_error="tx_scope_requires_disarmed_idle";return false;}tx_batch_only=batch_only;return true;}
const char *tx_scope(){return tx_batch_only?"batch":"all";}
bool set_tx_route(bool fixed) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(armed() || busy()){last_error="tx_route_requires_disarmed_idle";return false;}
    dock_dma_tx::shutdown();if(dock_dma_tx::select_fixed_route(fixed)!=ESP_OK){last_error="tx_route_selection_failed";return false;}return true;
#else
    if(fixed){last_error="tx_route_not_compiled";return false;}return true;
#endif
}
const char *tx_route(){
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_tx::fixed_route()?"fixed":"restore";
#else
    return "restore";
#endif
}
bool set_tx_mode(bool selected,uint32_t frequency) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(armed() || busy() || (selected && !dock_dma_tx::rounded_frequency_hz(frequency))) {last_error="tx_mode_requires_disarmed_valid_rate";return false;}
    dock_dma_tx::shutdown();tx_selected=selected;tx_frequency=frequency;return true;
#else
    (void)selected;(void)frequency;return false;
#endif
}
bool edge_read(uint8_t index,uint16_t *value){
    if(index>20 || !value) {last_error="edge_read_invalid_index";return false;}
    if(!armed() || busy()) {last_error="edge_read_requires_armed_idle";return false;}
    return command(LINK_EDGE_READ,uint16_t(index),value);
}
bool edge_clear(){
    if(!armed() || busy()) {last_error="edge_clear_requires_armed_idle";return false;}
    uint16_t ignored=0;return command(LINK_EDGE_CLEAR,uint16_t(0xa55a),&ignored);
}
bool tx_id_probe(){
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(!tx_selected || !dock_dma_rx::warm_session() || !armed() || busy()) {last_error="warm_continuous_rx_before_tx_probe";return false;}
    uint16_t value=0;force_tx_probe=true;const bool ok=command(LINK_ID,0,&value);force_tx_probe=false;return ok && value==0x5054;
#else
    return false;
#endif
}
bool read_capture_availability(bool &available) {
    uint8_t q[8],r[8];const auto begin=esp_timer_get_time();
    if(!start(LINK_TX_BAD_META,1,q))return false;
    const auto rx_begin=esp_timer_get_time();
    if(!read_bytes(r,8))return fail("capture_meta_short_response");
    counters.rx_us+=esp_timer_get_time()-rx_begin;std::memcpy(last_trace.response,r,8);last_trace.response_bytes=8;
    finish();counters.bytes+=8;++counters.exchanges;counters.command_us+=esp_timer_get_time()-begin;
    const auto codec_begin=esp_timer_get_time();const auto decoded=tx_capture_meta::decode(r,q);counters.codec_us+=esp_timer_get_time()-codec_begin;
    std::memcpy(captured_tx.meta_response,r,8);captured_tx.meta_status=r[1];
    if(decoded==tx_capture_meta::Result::Invalid)return fail("capture_meta_crc_sequence_or_status");
    captured_tx.meta_trusted=true;available=decoded==tx_capture_meta::Result::Available;
    if(available)captured_tx.flags_length=r[4]|uint16_t(r[5])<<8;
    return true;
}
bool read_tx_capture() {
    if(!armed() || busy()){last_error="tx_capture_requires_armed_idle";return false;}
    captured_tx={};const bool previous=capability_probe;capability_probe=true;
    bool ok=command(LINK_TX_CAPTURE_CAPS,0,&captured_tx.caps) && captured_tx.caps==0x0103;
    if(ok)ok=read_capture_availability(captured_tx.available);
    if(ok && !captured_tx.available){capability_probe=previous;
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
        if(dock_dma_tx::restore_fixed_tx_data()!=ESP_OK)return fail("diagnostic_tx_profile_restore_failed");
#endif
        captured_tx.trusted=true;return true;}
    for(unsigned i=0;i<4 && ok;i++){uint16_t word=0;ok=command(LINK_TX_BAD_WORD,i,&word);if(ok){captured_tx.bytes[2*i]=uint8_t(word);captured_tx.bytes[2*i+1]=uint8_t(word>>8);}}
    if(ok)ok=command(LINK_TX_BAD_META,0,&captured_tx.edges);
    if(ok)ok=command(LINK_TX_BAD_META,2,&captured_tx.generation);
    capability_probe=previous;
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(ok && dock_dma_tx::restore_fixed_tx_data()!=ESP_OK)return fail("diagnostic_tx_profile_restore_failed");
#endif
    captured_tx.trusted=ok;return ok;
}
TxCapture tx_capture(){return captured_tx;}
bool set_tx_phase(bool positive){
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(armed() || busy()){last_error="tx_phase_requires_disarmed_idle";return false;}
    dock_dma_tx::shutdown();tx_positive=positive;return true;
#else
    (void)positive;return false;
#endif
}
bool tx_phase_positive(){return tx_positive;}
bool arm_warmup_verified(){return arm_warm_verified;}
bool tx_mode(){return tx_selected;}
uint32_t tx_rate(){return tx_frequency;}
bool set_timing(Timing t) {
    if(armed() || busy() || t.half_us<1 || t.half_us>1000 || t.setup_us<1 || t.setup_us>1000 || t.guard_us<2 || t.guard_us>10000) { last_error="invalid_timing_or_armed";return false; }
    delays=t;ns_delays={t.half_us*1000,t.setup_us*1000,t.guard_us*1000};use_direct=false;return true;
}
Timing timing() { return delays; }
bool set_timing_ns(TimingNs t) {
    if(armed() || busy() || t.half_ns<10 || t.half_ns>1000000 || t.setup_ns<10 || t.setup_ns>1000000 || t.guard_ns<200 || t.guard_ns>1000000) { last_error="invalid_ns_timing_or_armed";return false; }
#if HAVE_FAST_GPIO
    ns_delays=t;use_direct=true;
    fast_gpio_initialize({t.half_ns,t.setup_ns,t.guard_ns});
    return true;
#else
    last_error="direct_gpio_not_compiled";return false;
#endif
}
TimingNs timing_ns() { return ns_delays; }
bool direct_gpio() { return use_direct; }
bool direct_gpio_compiled() { return HAVE_FAST_GPIO; }
bool sync_negotiated() {return sync_confirmed.load();}
bool dma_recreate_each_response() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::recreate_each_read();
#else
    return false;
#endif
}
bool dma_persistent_enabled() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::persistent_enabled();
#else
    return false;
#endif
}
bool dma_rx_compiled() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return true;
#else
    return false;
#endif
}
bool set_readout_tile(bool selected) {
    if(armed() || busy()) {last_error="readout_requires_disarmed_idle";return false;}
    use_tile=selected;return true;
}
bool readout_tile() {return use_tile;}
bool set_triangle_batch(bool selected) {
    if(armed() || busy()) {last_error="triangle_batch_requires_disarmed_idle";return false;}
    use_batch=selected;batch_confirmed=false;return true;
}
bool triangle_batch() {return use_batch;}
bool set_empty_tiles(bool selected) {
    if(armed() || busy()) {last_error="empty_tiles_requires_disarmed_idle";return false;}
    use_empty=selected;return true;
}
bool empty_tiles() {return use_empty;}
bool set_tile_bins(bool selected) {
    if(armed() || busy()) {last_error="tile_bins_requires_disarmed_idle";return false;}
    use_bins=selected;return true;
}
bool tile_bins() {return use_bins;}
bool set_host_prefill_skip(bool selected) {
    if(armed() || busy()) {last_error="host_prefill_requires_disarmed_idle";return false;}
    use_prefill_skip=selected;return true;
}
bool host_prefill_skip() {return use_prefill_skip;}
bool triangle_batch_negotiated() {return batch_confirmed.load();}
bool set_dma_continuous(bool selected) {
    if(armed() || busy()) {last_error="rx_mode_requires_disarmed_idle";return false;}
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    dock_dma_rx::shutdown();
    const auto result=dock_dma_rx::select_continuous(selected);
    if(result!=ESP_OK) {last_error="rx_mode_selection_failed";return false;}return true;
#else
    if(selected) {last_error="dma_rx_not_compiled";return false;}return true;
#endif
}
const char *dma_rx_mode() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::continuous()?"continuous":"finite";
#else
    return "finite";
#endif
}
dma_stream::Stats stream_stats() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::stream_stats();
#else
    return {};
#endif
}
dma_stream::TimingStats stream_timing() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::stream_timing();
#else
    return {};
#endif
}
bool set_dma_scope(bool bulk_only) {
    if(armed() || busy()) {last_error="dma_scope_requires_disarmed_idle";return false;}
    dma_bulk_only=bulk_only;return true;
}
const char *dma_scope() {return dma_bulk_only?"bulk":"all";}
bool set_dma_optimize(bool success_snapshot,bool zero_copy_view,uint32_t spin_budget_us) {
    if(armed() || busy()) {last_error="dma_optimize_requires_disarmed_idle";return false;}
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    auto options=dock_dma_rx::optimize_options();options.success_snapshot=success_snapshot;options.zero_copy_view=zero_copy_view;options.spin_budget_us=spin_budget_us;
    if(dock_dma_rx::set_optimize_options(options)!=ESP_OK) {last_error="dma_optimize_invalid_options";return false;}
    return true;
#else
    if(!success_snapshot || zero_copy_view || spin_budget_us) {last_error="dma_rx_not_compiled";return false;}
    return true;
#endif
}
bool set_tx_reset_policy(uint32_t policy) {
    if(armed() || busy()) {last_error="tx_reset_policy_requires_disarmed_idle";return false;}
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(policy>PARLIO_TX_DOCK_RESET_POLICY_MASK) {last_error="tx_reset_policy_invalid";return false;}
    parlio_tx_dock_set_reset_policy(policy);return true;
#else
    if(policy) {last_error="dma_rx_not_compiled";return false;}
    return true;
#endif
}
uint32_t tx_reset_policy() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return parlio_tx_dock_reset_policy();
#else
    return 0;
#endif
}
bool dma_optimize_success_snapshot() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::optimize_options().success_snapshot;
#else
    return true;
#endif
}
bool crc_bench(uint32_t iterations,CrcBench &out) {
    if(armed() || busy()) {last_error="crc_bench_requires_disarmed_idle";return false;}
    if(!iterations || iterations>2000) {last_error="crc_bench_iterations_1_2000";return false;}
    static EXT_RAM_BSS_ATTR uint8_t buffer[2048];
    static uint16_t table[256];
    for(unsigned i=0;i<256;i++) {uint16_t v=uint16_t(i<<8);for(int b=0;b<8;b++) v=(v&0x8000)?uint16_t((v<<1)^0x1021):uint16_t(v<<1);table[i]=v;}
    for(unsigned i=0;i<sizeof(buffer);i++) buffer[i]=uint8_t(i*37+11);
    out=CrcBench{};out.iterations=iterations;out.bytes=sizeof(buffer);
    uint16_t a=0,b=0,c=0;
    auto begin=esp_timer_get_time();
    for(uint32_t n=0;n<iterations;n++) {buffer[n&7]^=1;a=link_crc16_extend_bytewise(0xffff,buffer,sizeof(buffer));}
    out.bitwise_us=uint64_t(esp_timer_get_time()-begin);
    begin=esp_timer_get_time();
    for(uint32_t n=0;n<iterations;n++) {buffer[n&7]^=1;uint16_t v=0xffff;const uint8_t *p=buffer;for(unsigned k=0;k<sizeof(buffer);k++) v=uint16_t((v<<8)^table[uint8_t((v>>8)^*p++)]);b=v;}
    out.onetable_us=uint64_t(esp_timer_get_time()-begin);
    begin=esp_timer_get_time();
    for(uint32_t n=0;n<iterations;n++) {buffer[n&7]^=1;c=link_crc16_extend(0xffff,buffer,sizeof(buffer));}
    out.slice8_us=uint64_t(esp_timer_get_time()-begin);
    out.crc_bitwise=a;out.crc_onetable=b;out.crc_slice8=c;out.equal=(a==b && b==c);
    return true;
}
bool set_reuse_stream_crc(bool enabled) {
    if(armed() || busy()) {last_error="dma_optimize_requires_disarmed_idle";return false;}
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    auto options=dock_dma_rx::optimize_options();options.reuse_stream_crc=enabled;
    if(dock_dma_rx::set_optimize_options(options)!=ESP_OK) {last_error="dma_optimize_invalid_options";return false;}
    return true;
#else
    if(enabled) {last_error="dma_rx_not_compiled";return false;}
    return true;
#endif
}
bool dma_optimize_reuse_stream_crc() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::optimize_options().reuse_stream_crc;
#else
    return false;
#endif
}
bool dma_optimize_zero_copy_view() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::optimize_options().zero_copy_view;
#else
    return false;
#endif
}
uint32_t dma_optimize_spin_budget_us() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::optimize_options().spin_budget_us;
#else
    return 0;
#endif
}
bool set_dma_rx(uint32_t frequency) {
    if(armed() || busy()) { last_error="dma_requires_disarmed_idle";return false; }
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(frequency && !dock_dma_rx::rounded_frequency_hz(frequency)) { last_error="unsupported_dma_frequency";return false; }
    dock_dma_rx::shutdown();dma_frequency=frequency;last_error="none";return true;
#else
    if(frequency) { last_error="dma_rx_not_compiled";return false; }
    dma_frequency=0;return true;
#endif
}
uint32_t dma_rx_frequency() { return dma_frequency; }
const char *rx_transport() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(dma_frequency && dock_dma_rx::continuous()) return "hybrid_gpio_parlio_dma_continuous";
    if(dma_frequency) return dma_bulk_only?"hybrid_gpio_parlio_dma_master":dock_dma_rx::transport_name();
#endif
    return "gpio";
}
uint32_t dma_rx_actual_frequency() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    return dock_dma_rx::rounded_frequency_hz(dma_frequency);
#else
    return 0;
#endif
}
uint32_t dma_rx_source_frequency() {
    return dma_rx_clock_plan().source_hz;
}
uint32_t dma_rx_clock_divider() {
    return dma_rx_clock_plan().integer;
}
Periods periods(bool read) {
    if(read && dma_frequency && !dma_bulk_only) return {};
#if HAVE_FAST_GPIO
    if(use_direct) {
        const auto &p=fast_gpio_periods[read?1:0];
        return {p.intervals,p.min_cycles,p.max_cycles,fast_gpio_cpu_hz,p.total_cycles,fast_gpio_extrema_available};
    }
#else
    (void)read;
#endif
    return {};
}
Stats stats() {
    auto result=counters;
#if defined(CONFIG_DOCK_EXPERIMENTAL_DMA_RX) || defined(CONFIG_DOCK_MEM_PROBE_DMA)
    result.dma_activity=dock_dma_rx::activity_stats();
    const auto txphases=dock_dma_tx::phase_stats();result.tx_phase_timer_calls=txphases.timer_calls;for(unsigned i=0;i<8;i++)result.tx_phase_us[i]=txphases.us[i];
    const auto tx=dock_dma_tx::counters();uint64_t driver[8];parlio_tx_dock_counts64(driver);
    const auto tx_session=dock_dma_tx::mem_session_stats();
    const uint64_t txvalues[]={tx.allocations,tx.payload_frees,tx.unit_allocations,tx.deletes,tx.enables,tx.disables,tx.transmits,tx.completions,tx.bytes,tx.dma_bytes,tx.copy_bytes,driver[0],driver[1],driver[2],driver[3],driver[4],driver[5],driver[6],driver[7],tx_session.register_restores,tx_session.restore_failures};
    static_assert(sizeof(txvalues)/sizeof(txvalues[0])==dma_activity::COUNT-dma_activity::TX_PAYLOAD_ALLOCATIONS,"TXcounter schema mismatch");
    for(unsigned i=0;i<sizeof(txvalues)/sizeof(txvalues[0]);i++)result.dma_activity.value[dma_activity::TX_PAYLOAD_ALLOCATIONS+i]=txvalues[i];
#endif
    return result;
}
Trace trace() { return last_trace; }
const char *error() { return last_error.load(); }
bool command(uint8_t op,uint16_t value,uint16_t *result) {
    uint8_t q[8],r[8];auto begin=esp_timer_get_time();
    if(op==TRI_BATCH || op==R2_BATCH || op==R2_UPLOAD_BATCH)return fail("batch_requires_extended_request");
    if(op==MODEL_LOAD || op==MODEL_POSE)return fail("model_requires_extended_request");
    if(op==TRI_ROW || op==TILE_READ) return fail("readout_requires_extended_response");
    if(!start(op,value,q)) return false;
    const auto rx_begin=esp_timer_get_time();const auto codec_before_rx=counters.codec_us;
    if(!read_response(r,8,q)) return fail(request_dma?"dma_response_failed":"short_response");
    if(request_dma && !wait(0)) return fail("dma_response_ready_stuck_high");
    if(!request_dma) { std::memcpy(last_trace.response,r,sizeof(r));last_trace.response_bytes=sizeof(r); }
    counters.rx_us+=esp_timer_get_time()-rx_begin-(counters.codec_us-codec_before_rx);
    finish();counters.bytes+=8;++counters.exchanges;counters.command_us+=esp_timer_get_time()-begin;
    const auto codec_begin=esp_timer_get_time();
    const bool model_op=op==MODEL_CAPS || op==MODEL_DRAW;
    const bool valid=op>=FRAME_TIMING_CAPS && op<=FRAME_TIMING_HI?frame_timing_response(r,q):model_op?model_validate_response(r,q):
        (op>=R2_NOP && op<=FIRE_DRAW?raster2d_response(r,q):link_validate_response(r,q));counters.codec_us+=esp_timer_get_time()-codec_begin;
    if(!valid) return fail(model_op?"model_response_crc_status_or_sequence":"response_crc_status_or_sequence");
    if(op==TRI_BATCH_CAPS) batch_confirmed=true;
    if(result) *result=r[4]|uint16_t(r[5])<<8;
    return true;
}
bool triangles(const uint16_t *records,unsigned count) {
    if(!use_batch || !batch_confirmed.load() || !records || count<1 || count>64) return fail("invalid_triangle_batch");
    uint8_t q[8],r[8];const auto begin=esp_timer_get_time();
    if(!start(TRI_BATCH,uint16_t(0x100|count),q,records,count)) return false;
    const auto rx_begin=esp_timer_get_time();const auto codec_before_rx=counters.codec_us;
    if(!read_response(r,8,q)) return fail(request_dma?"dma_batch_response_failed":"short_batch_response");
    if(request_dma && !wait(0)) return fail("dma_batch_ready_stuck_high");
    if(!request_dma) {std::memcpy(last_trace.response,r,8);last_trace.response_bytes=8;}
    counters.rx_us+=esp_timer_get_time()-rx_begin-(counters.codec_us-codec_before_rx);
    finish();counters.bytes+=8;++counters.exchanges;counters.command_us+=esp_timer_get_time()-begin;
    const auto codec_begin=esp_timer_get_time();const bool valid=link_validate_response(r,q);
    counters.codec_us+=esp_timer_get_time()-codec_begin;
    return valid || fail("batch_response_crc_status_or_sequence");
}
static bool scene_batch(uint8_t op,const uint16_t *records,unsigned count) {
    if(!all_scenes_negotiated() || !records || count<1 || count>64) return fail("invalid_2d_batch");
    uint8_t q[8],r[8];const auto begin=esp_timer_get_time();
    if(!start(op,uint16_t(0x100|count),q,records,count)) return false;
    const auto rx_begin=esp_timer_get_time(),codec_before_rx=counters.codec_us;
    if(!read_response(r,8,q)) return fail("2d_batch_response_failed");
    if(request_dma && !wait(0)) return fail("2d_batch_ready_stuck_high");
    if(!request_dma) {std::memcpy(last_trace.response,r,8);last_trace.response_bytes=8;}
    counters.rx_us+=esp_timer_get_time()-rx_begin-(counters.codec_us-codec_before_rx);
    finish();counters.bytes+=8;++counters.exchanges;counters.command_us+=esp_timer_get_time()-begin;
    const auto codec_begin=esp_timer_get_time();const bool valid=raster2d_response(r,q);
    counters.codec_us+=esp_timer_get_time()-codec_begin;
    if(!valid) return fail("2d_batch_response_crc_status_or_sequence");
    if(op==R2_BATCH) {++counters.scene_batches;counters.scene_records+=count;}
    else {++counters.scene_upload_batches;counters.scene_upload_records+=count;}
    return true;
}
namespace {
StripStats strip_counters;
constexpr unsigned strip_words=3072,strip_wire_bytes=8+2*strip_words+4;
std::atomic<bool> strip_tolerant{false};
// Received strips that wait to be expanded. The link task goes on with the next strip; it and
// the drawing task expand them when they have nothing else to do.
struct Unpack {uint8_t *raw=nullptr;uint32_t bytes=0;uint16_t rows=0;uint16_t *pixels=nullptr;};
// Two pictures: the lists of the next one may go out while the last strips of this one are expanded.
struct StripRound {
    strip_share::Share<Unpack,24> unpacks; // a whole picture, also of strips of 16 rows
    std::atomic<bool> closed{true},unpack_failed{false};bool open=false; // open: drawing task only
} strip_rounds[2];
std::atomic<unsigned> rounds_open{0};
unsigned receiving=0; // link task only: the round of the list on the wire
std::atomic<bool> split_selected{true};
std::atomic<uint32_t> unpack_strips{0},unpack_helped{0};std::atomic<uint64_t> unpack_time{0};
bool unpack_one(StripRound &round,bool helper) {
    return round.unpacks.one([&](const Unpack &u) {
        const auto begin=esp_timer_get_time();
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
        if(!dock_dma_rx::expand_strip(u.raw,u.bytes,reinterpret_cast<uint8_t *>(u.pixels),u.rows*1280u))round.unpack_failed=true;
#else
        if(!strip_rle::expand(u.raw,u.bytes,u.pixels,u.rows*640u))round.unpack_failed=true;
#endif
        unpack_time.fetch_add(uint64_t(esp_timer_get_time()-begin));++unpack_strips;if(helper)++unpack_helped;
    });
}
// kept: the reply was right or wrong, but pixels was not written.
bool strip_exchange(uint8_t *wire,unsigned count,unsigned rows,uint16_t *pixels,bool &damaged,bool compact,bool *kept=nullptr) {
    damaged=false;
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(!strip_confirmed.load() || !count || count>strip_words) return fail("strip_not_negotiated");
    const StripRequest request{wire,count,rows!=0};
    compact=compact && rows;
    if(compact)wire[8+2*count-1]=0xf1; // the end word asks for a compact reply
    uint8_t q[8];const auto begin=esp_timer_get_time();link_steps::begin();
    if(!start(STRIP_LIST,uint16_t(count),q,nullptr,0,nullptr,&request)) return false;
    const auto rx_begin=esp_timer_get_time();uint16_t units=0;
    if(rows) {
        if(!request_dma) return fail("strip_requires_dma_rx");
        std::size_t body=0,tokens=0;
        auto *slot=compact && kept && split_selected.load()?strip_rounds[receiving].unpacks.next():nullptr;
        auto result=dock_dma_rx::configure(dma_frequency,true);
        if(result==ESP_OK) result=dock_dma_rx::read_strip(reinterpret_cast<uint8_t *>(pixels),rows*1280u,q,&units,compact,&body,slot?slot->raw:nullptr,strip_rle::scan_bytes,&tokens);
        if(tokens) {
            *kept=true;
            if(result==ESP_OK) {slot->bytes=uint32_t(tokens);slot->rows=uint16_t(rows);slot->pixels=pixels;strip_rounds[receiving].unpacks.add();}
        }
        counters.dma_last_error=int32_t(result);counters.codec_us+=dock_dma_rx::stream_codec_us();link_steps::totals.codec_us+=dock_dma_rx::stream_codec_us();
        damaged=result==ESP_ERR_INVALID_CRC;
        if(result!=ESP_OK && !damaged) {strip_failed_stage=dock_dma_rx::stage();strip_failed_us=uint32_t(esp_timer_get_time()-rx_begin);strip_failed_rows=rows;return fail(result==ESP_ERR_NOT_ALLOWED?"strip_list_refused":"strip_receive_failed");}
        ++counters.dma_frames;counters.dma_sync_valid=true;counters.sync_prefix_bytes+=LINK_SYNC_PREFIX;
        counters.bytes+=LINK_SYNC_PREFIX+8+body;strip_counters.reply_bytes+=LINK_SYNC_PREFIX+8+body;link_steps::totals.reply_bytes+=LINK_SYNC_PREFIX+8+body;++strip_counters.replies;
    } else {
        uint8_t r[8];
        if(!read_bytes(r,8)) return fail("short_strip_response");
        std::memcpy(last_trace.response,r,8);last_trace.response_bytes=8;
        // Bytes 4..5 are the device time here, not an echo of the request value.
        if(r[0]!=0x5a || r[2]!=q[2] || r[3]!=2 || link_crc16(r,6)!=(r[6]|r[7]<<8)) return fail("strip_response_invalid");
        if(r[1]) {std::snprintf(refusal,sizeof refusal,"status %u, %u words, after %u us, %s",r[1],count,unsigned(esp_timer_get_time()-begin),dock_dma_tx::sent_list_check(wire,12+2*count));return fail("strip_list_refused");}
        units=uint16_t(r[4]|r[5]<<8);counters.bytes+=8;strip_counters.reply_bytes+=8;
    }
    counters.rx_us+=esp_timer_get_time()-rx_begin;
    if(!wait(0)) return fail("strip_ready_stuck_high");
    finish();++counters.exchanges;
    ++strip_counters.lists;strip_counters.list_bytes+=12+2*count;strip_counters.device_units+=units;link_steps::mark(link_steps::Finish);++link_steps::totals.strips;link_steps::totals.list_bytes+=12+2*count;link_steps::totals.device_units+=units;strip_counters.busy_us+=uint64_t(esp_timer_get_time()-begin);
    return true;
#else
    (void)wire;(void)count;(void)rows;(void)pixels;(void)compact;return fail("dma_rx_not_built");
#endif
}
StripDamage last_damage;uint8_t *damaged_copy=nullptr;
bool strip_transfer(uint8_t *wire,unsigned count,unsigned rows,uint16_t *pixels) {
    bool damaged=false,kept=false;
    if(!strip_exchange(wire,count,rows,pixels,damaged,strip_compact_confirmed.load() && strip_compact_selected.load(),&kept))return false;
    if(!damaged)return true;
    // Only the end word: nothing is drawn again, the same strip is sent again, as plain pixels.
    alignas(4) uint8_t again[8+2+4];again[8]=uint8_t(rows);again[9]=0xf0;
    ++strip_counters.rereads;
    if(!damaged_copy)damaged_copy=static_cast<uint8_t *>(heap_caps_malloc(40960,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
    const bool compare=damaged_copy && !kept; // kept tokens were never made into pixels
    if(compare)std::memcpy(damaged_copy,pixels,rows*1280u);
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    const uint32_t stream_offset=dock_dma_rx::stream_stats().last_match_offset;
#else
    const uint32_t stream_offset=0;
#endif
    if(!strip_exchange(again,1,rows,pixels,damaged,false))return false;
    if(!damaged) {
        if(!compare) {last_damage={};last_damage.rows=rows;last_damage.stream_offset=stream_offset;}
        else {
            StripDamage d;d.rows=rows;d.stream_offset=stream_offset;const auto *good=reinterpret_cast<const uint8_t *>(pixels);
            for(uint32_t i=0;i<rows*1280u;++i)if(damaged_copy[i]!=good[i]) {if(!d.count++)d.first=i;d.last=i;}
            const uint32_t from=std::min<uint32_t>(d.first&~7u,rows*1280u-sizeof(d.bad));
            std::memcpy(d.bad,damaged_copy+from,sizeof(d.bad));std::memcpy(d.good,good+from,sizeof(d.good));last_damage=d;
        }
        return true;
    }
    ++strip_counters.damaged;
    return strip_tolerant.load() || fail("strip_pixels_crc");
}
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
struct StripJob {int8_t buffer;uint8_t round,rows;uint16_t count;uint16_t *pixels;};
struct StripWorker {
    static constexpr unsigned buffers=36; // a whole frame and most of the next: the caller is free while the link works
    uint8_t *wire[buffers]{};
    QueueHandle_t jobs=nullptr,free=nullptr;
    SemaphoreHandle_t drained=nullptr;
    std::atomic<bool> failed{false},skip{false};
    TaskHandle_t task=nullptr;
} strip_worker;
std::atomic<bool> pack_ahead_selected{true};
// Packs the list that waits behind the one in progress. sequence is already the next one's.
[[maybe_unused]] void pack_next_strip() { // called by start() on the device
    StripJob next;
    if(!pack_ahead_selected.load() || !strip_worker.jobs || !tx_selected || xTaskGetCurrentTaskHandle()!=strip_worker.task || xQueuePeek(strip_worker.jobs,&next,0)!=pdTRUE || next.buffer<0 || !next.count || !next.rows)return;
    auto *wire=strip_worker.wire[next.buffer];uint8_t header[8];
    if(strip_compact_confirmed.load() && strip_compact_selected.load())wire[8+2*next.count-1]=0xf1; // as strip_exchange() does
    link_make_request(header,uint8_t(STRIP_LIST|LINK_SYNC_TAG),sequence,next.count&255,next.count>>8);
    dock_dma_tx::pack_ahead(wire,12+2*next.count,header);
}
std::atomic<unsigned> link_backlog{6}; // strips that wait before the link task expands one between two lists
void strip_task(void *) {
    StripJob job;bool first=true;
    for(;;) {
        // The link first; expanding only while no list waits.
        // With two pictures on their way a list always waits: then this task takes its share too.
        auto &now=strip_rounds[receiving],&other=strip_rounds[receiving^1];
        const auto expand=[&] {const bool did=unpack_one(other,false) || unpack_one(now,false);if(did)xSemaphoreGive(strip_worker.drained);return did;};
        if(rounds_open.load()>1 && other.unpacks.backlog()+now.unpacks.backlog()>=link_backlog.load())expand();
        while(xQueueReceive(strip_worker.jobs,&job,0)!=pdTRUE)
            if(!expand()) {if(xQueueReceive(strip_worker.jobs,&job,portMAX_DELAY)==pdTRUE)break;}
        receiving=job.round;
        if(job.buffer<0) {first=true;dock_dma_tx::drop_ahead();strip_rounds[job.round].closed=true;xSemaphoreGive(strip_worker.drained);continue;}
        if(first) {link_steps::resume();first=false;}
        // After an error or a cancel the remaining lists of this frame are only returned.
        if(!strip_worker.failed.load() && !strip_worker.skip.load() &&
           !strip_transfer(strip_worker.wire[job.buffer],job.count,job.rows,job.pixels)) {strip_worker.failed=true;dock_dma_tx::drop_ahead();}
        else if(strip_worker.failed.load() || strip_worker.skip.load())dock_dma_tx::drop_ahead();
        xSemaphoreGive(strip_worker.drained); // there may be a strip to expand
        xQueueSend(strip_worker.free,&job.buffer,portMAX_DELAY);
    }
}
bool strip_prepare() {
    auto &w=strip_worker;
    crc32_fast::build();
    if(w.jobs)return true;
    for(auto &b:w.wire) {
        if(!b)b=static_cast<uint8_t *>(heap_caps_aligned_alloc(64,strip_wire_bytes,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
        if(!b)return false;
    }
    for(auto &round:strip_rounds) {auto &unpacks=round.unpacks;unpacks.reset();
    for(unsigned i=0;i<unpacks.count;++i) {
        auto *u=unpacks.next();
        if(!u->raw)u->raw=static_cast<uint8_t *>(heap_caps_aligned_alloc(64,strip_rle::scan_bytes,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
        if(!u->raw)return false;
        unpacks.add();
    }
    unpacks.reset();}
    if(!w.free)w.free=xQueueCreate(StripWorker::buffers,sizeof(int8_t));
    if(!w.drained)w.drained=xSemaphoreCreateBinary();
    auto jobs=xQueueCreate(StripWorker::buffers+2,sizeof(StripJob));
    if(!w.free || !w.drained || !jobs) {if(jobs)vQueueDelete(jobs);return false;}
    w.jobs=jobs;
    if(xTaskCreatePinnedToCore(strip_task,"strip_link",8192,nullptr,5,&w.task,1)!=pdPASS) {w.jobs=nullptr;vQueueDelete(jobs);return false;}
    for(int8_t i=0;i<int8_t(StripWorker::buffers);++i)xQueueSend(w.free,&i,0);
    return true;
}
#endif
}
bool set_strip_mode(bool selected) {
    if(armed() || busy()) {last_error="strip_mode_requires_disarmed_idle";return false;}
    strip_selected=selected;return true;
}
bool strip_mode() {return strip_selected;}
const char *strip_failure() {return strip_failed_stage;}
const char *strip_refusal() {return refusal;}
uint32_t strip_failure_us() {return strip_failed_us;}
void set_strip_compact(bool selected) {strip_compact_selected=selected;}
void set_strip_split(bool selected) {split_selected=selected;}
StripSplit strip_split() {return {split_selected.load(),unpack_strips.load(),unpack_helped.load(),unpack_time.load()};}
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
void set_pack_ahead(bool on) {pack_ahead_selected=on;}
#else
void set_pack_ahead(bool) {}
#endif
bool strip_compact() {return strip_compact_selected && strip_compact_confirmed;}
bool strip_negotiated() {return armed() && strip_selected && strip_confirmed.load();}
bool strip_blend() {return strip_negotiated() && strip_blend_confirmed;}
unsigned strip_rows() {return 1u<<lab::strip::shift_now();}
StripStats strip_stats() {return strip_counters;}
StripDamage strip_damage() {return last_damage;}
void set_strip_tolerance(bool show_damaged) {strip_tolerant=show_damaged;}
bool relink(bool (*connect)()) {
    if(busy() || armed())return false;
    if(!connect())return false;
    ++strip_counters.relinks;return true;
}
bool StripSink::begin(bool (*cancelled)(void *),void *context,bool behind) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(open || !busy() || !strip_negotiated()) {last_error="strip_requires_open_frame";return false;}
    if(!strip_prepare()) {last_error="strip_worker_allocation_failed";return false;}
    const bool other=strip_rounds[0].open || strip_rounds[1].open;
    if(other && (!behind || (strip_rounds[0].open && strip_rounds[1].open) || strip_worker.failed.load() || strip_worker.skip.load())) {last_error="strip_requires_open_frame";return false;}
    round=strip_rounds[0].open?1:0;auto &r=strip_rounds[round];
    r.unpacks.reset();r.unpack_failed=false;r.closed=false;r.open=true;++rounds_open;
    if(!other) {strip_worker.failed=false;strip_worker.skip=false;}
    cancel=cancelled;ctx=context;sealed=false;open=true;return true;
#else
    (void)cancelled;(void)context;(void)behind;return false;
#endif
}
uint16_t *StripSink::acquire() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(!open || sealed || strip_worker.failed.load() || (cancel && cancel(ctx)))return nullptr;
    int8_t index;
    if(xQueueReceive(strip_worker.free,&index,portMAX_DELAY)!=pdTRUE)return nullptr;
    return reinterpret_cast<uint16_t *>(strip_worker.wire[index]+8);
#else
    return nullptr;
#endif
}
bool StripSink::submit(uint16_t *words,unsigned count,unsigned rows,uint16_t *pixels) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    for(unsigned i=0;i<StripWorker::buffers;++i)if(reinterpret_cast<uint8_t *>(words)==strip_worker.wire[i]+8) {
        const StripJob job{int8_t(i),uint8_t(round),uint8_t(rows),uint16_t(count),pixels};
        return xQueueSend(strip_worker.jobs,&job,portMAX_DELAY)==pdTRUE && !strip_worker.failed.load();
    }
#else
    (void)words;(void)count;(void)rows;(void)pixels;
#endif
    return false;
}
void StripSink::seal() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(!open || sealed)return;
    sealed=true;const StripJob close{-1,uint8_t(round),0,0,nullptr};
    xQueueSend(strip_worker.jobs,&close,portMAX_DELAY);
#endif
}
bool StripSink::end() {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(!open)return false;
    auto &r=strip_rounds[round];
    if(cancel && cancel(ctx))strip_worker.skip=true;
    seal();open=false;
    // The link task closes after its last strip; what it is expanding then is finished too.
    for(;;) {
        if(unpack_one(r,true))continue;
        if(r.closed.load() && !unpack_one(r,true) && r.unpacks.done())break;
        xSemaphoreTake(strip_worker.drained,portMAX_DELAY);
    }
    // A buffer that was filled but never submitted goes back here.
    r.open=false;--rounds_open;
    if(!strip_rounds[round^1].open && uxQueueMessagesWaiting(strip_worker.free)!=StripWorker::buffers) {
        xQueueReset(strip_worker.free);
        for(int8_t i=0;i<int8_t(StripWorker::buffers);++i)xQueueSend(strip_worker.free,&i,0);
    }
    if(r.unpack_failed.load() && !strip_worker.failed.load()) {last_error="strip_unpack_failed";return false;}
    return !strip_worker.skip.load() && !strip_worker.failed.load();
#else
    return false;
#endif
}
StripSink::~StripSink() {if(open) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    strip_worker.skip=true;
#endif
    end();}
}
bool draw2d_batch(const uint16_t *records,unsigned count) { return scene_batch(R2_BATCH,records,count); }
bool upload2d(const uint16_t words[1024]) {
    if(!all_scenes_negotiated() || !words) return fail("invalid_2d_upload");
    if(!command(R2_UPLOAD_RESET,0)) return false;
    if(!scene_batch(R2_UPLOAD_BATCH,words,64) || !scene_batch(R2_UPLOAD_BATCH,words+640,38)) return false;
    for(unsigned i=1020;i<1024;i++) {
        uint16_t cursor=0;
        if(!command(R2_UPLOAD_WORD,words[i],&cursor)) return false;
        if(cursor!=i+1) return fail("2d_upload_cursor_mismatch");
    }
    return true;
}
bool set_model_mode(bool selected) {
    if(armed() || busy()) {last_error="model_requires_disarmed_idle";return false;}
    use_model=selected;model_confirmed=false;model_loaded=false;return true;
}
bool model_mode() {return use_model;}
bool model_negotiated() {return model_confirmed.load();}
bool model_resident() {return model_loaded.load();}
// Explicit capability query. A device without MODEL_* answers status 2, which
// response validation rejects, so the caller fails visibly instead of falling back.
bool model_caps(uint16_t *max_vertices,uint16_t *max_triangles) {
    if(!use_model) return fail("model_not_selected");
    uint16_t vertices=0,triangles_max=0;
    if(!command(MODEL_CAPS,0,&vertices) || (vertices&255)!=MODEL_MAX_VERTICES || (vertices>>8)!=MODEL_FORMAT) return fail("model_caps_vertices_rejected");
    if(!command(MODEL_CAPS,1,&triangles_max) || (triangles_max&255)!=MODEL_MAX_TRIANGLES) return fail("model_caps_triangles_rejected");
    model_confirmed=true;
    if(max_vertices) *max_vertices=vertices&255;
    if(max_triangles) *max_triangles=triangles_max&255;
    return true;
}
static bool model_exchange(uint8_t op,uint16_t value,const ModelRequest *request,uint8_t r[8],uint8_t q[8]) {
    const auto begin=esp_timer_get_time();
    if(!start(op,value,q,nullptr,0,request)) return false;
    const auto rx_begin=esp_timer_get_time();const auto codec_before_rx=counters.codec_us;
    if(!read_response(r,8,q)) return fail(request_dma?"dma_model_response_failed":"short_model_response");
    if(request_dma && !wait(0)) return fail("dma_model_ready_stuck_high");
    if(!request_dma) {std::memcpy(last_trace.response,r,8);last_trace.response_bytes=8;}
    counters.rx_us+=esp_timer_get_time()-rx_begin-(counters.codec_us-codec_before_rx);
    finish();counters.bytes+=8;++counters.exchanges;counters.command_us+=esp_timer_get_time()-begin;
    const auto codec_begin=esp_timer_get_time();const bool valid=model_validate_response(r,q);
    counters.codec_us+=esp_timer_get_time()-codec_begin;
    return valid || fail("model_response_crc_status_or_sequence");
}
bool model_load(const model_vertex_t *vertices,unsigned vertex_count,const model_triangle_t *triangles_in,unsigned triangle_count) {
    if(!use_model || !model_confirmed.load()) return fail("model_not_negotiated");
    model_loaded=false;
    ModelRequest request;request.vertices=vertices;request.vertex_count=vertex_count;request.triangles=triangles_in;request.triangle_count=triangle_count;
    uint8_t q[8],r[8];const auto begin=esp_timer_get_time();
    if(!model_exchange(MODEL_LOAD,uint16_t(vertex_count|(triangle_count<<8)),&request,r,q)) return false;
    counters.model_load_us+=esp_timer_get_time()-begin;++counters.model_loads;model_loaded=true;return true;
}
bool model_pose(const model_pose_t &pose,uint16_t *valid_vertices) {
    if(!use_model || !model_confirmed.load() || !model_loaded.load()) return fail("model_not_loaded");
    ModelRequest request;request.pose=&pose;
    uint8_t q[8],r[8];const auto begin=esp_timer_get_time();
    if(!model_exchange(MODEL_POSE,uint16_t(MODEL_FORMAT<<8),&request,r,q)) return false;
    counters.model_pose_us+=esp_timer_get_time()-begin;++counters.model_poses;
    if(valid_vertices) *valid_vertices=r[4];
    return true;
}
bool model_draw(uint8_t tile_x,uint8_t tile_y,uint16_t *drawn,uint16_t *skipped) {
    if(!use_model || !model_confirmed.load() || !model_loaded.load()) return fail("model_not_loaded");
    uint16_t result=0;const auto begin=esp_timer_get_time();
    if(!command(MODEL_DRAW,uint16_t(tile_x|(tile_y<<8)),&result)) return false;
    counters.model_draw_us+=esp_timer_get_time()-begin;++counters.model_draws;
    if(drawn) *drawn=result&255;
    if(skipped) *skipped=result>>8;
    return true;
}
bool row(uint8_t y,uint8_t plane,uint16_t words[32]) {
    uint8_t q[8],r[74];auto begin=esp_timer_get_time();

    if(!start(TRI_ROW,uint16_t(y)|(uint16_t(plane)<<8),q)) return false;
    const auto rx_begin=esp_timer_get_time();const auto codec_before_rx=counters.codec_us;
    if(request_dma) {
        // DMA clocks the complete bounded response. Eight-byte device errors
        // are rejected by header/status validation after this read; no image
        // data is published before header and bound payload CRCs both pass.
        if(!read_response(r,sizeof(r),q)) return fail("dma_row_failed");
    } else {
        if(!read_bytes(r,8)) return fail("short_row_header");
        std::memcpy(last_trace.response,r,8);last_trace.response_bytes=8;
        const auto header_begin=esp_timer_get_time();
        const bool valid_header=link_validate_response(r,q);counters.codec_us+=esp_timer_get_time()-header_begin;
        if(!valid_header) return fail("row_header_crc_status_or_sequence");
        if(!read_bytes(r+8,66)) return fail("short_row_payload");
    }
    if(!request_dma) { std::memcpy(last_trace.response,r,sizeof(r));last_trace.response_bytes=sizeof(r); }
    counters.rx_us+=esp_timer_get_time()-rx_begin-(counters.codec_us-codec_before_rx);
    if(!wait(0)) return fail("row_ready_stuck_high");
    finish();
    counters.bytes+=74;++counters.exchanges;++counters.rows;counters.row_us+=esp_timer_get_time()-begin;
    const auto codec_begin=esp_timer_get_time();
    const bool valid=triangle_row_decode(r,sizeof(r),q,words);counters.codec_us+=esp_timer_get_time()-codec_begin;
    if(!valid) return fail("row_crc_or_metadata");
    return true;
}
bool tile(uint8_t plane,uint16_t words[1024]) {
    static EXT_RAM_BSS_ATTR uint8_t response[2058];uint8_t q[8];const auto begin=esp_timer_get_time();
    const uint8_t *tile_view=nullptr; // set only by the opt-in zero-copy stream view
    if(!use_tile || plane>1 || !words) return fail("tile_readout_not_selected");
    if(!start(TILE_READ,uint16_t(plane)<<8,q)) return false;
    const auto rx_begin=esp_timer_get_time();const auto codec_before_rx=counters.codec_us;
    if(request_dma) {
        if(!read_response(response,sizeof(response),q,&tile_view)) return fail("dma_tile_failed");
    } else {
        if(!read_bytes(response,8)) return fail("short_tile_header");
        const auto header_begin=esp_timer_get_time();
        const bool valid=link_validate_response(response,q);counters.codec_us+=esp_timer_get_time()-header_begin;
        if(!valid) return fail("tile_header_crc_status_or_sequence");
        if(!read_bytes(response+8,sizeof(response)-8)) return fail("short_tile_payload");
        last_trace.response_bytes=sizeof(last_trace.response);last_trace.response_total_bytes=sizeof(response);last_trace.response_truncated=true;
        std::memcpy(last_trace.response,response,sizeof(last_trace.response));
    }
    counters.rx_us+=esp_timer_get_time()-rx_begin-(counters.codec_us-codec_before_rx);
    if(!wait(0)) return fail("tile_ready_stuck_high");
    finish();counters.bytes+=sizeof(response);++counters.exchanges;++counters.tiles;counters.row_us+=esp_timer_get_time()-begin;
    const auto codec_begin=esp_timer_get_time();
    const uint8_t *tile_data=tile_view?tile_view:response;
    // The stream parser verified this exact body (header and payload CRC); with the
    // opt-in only the header is re-checked. Every other path validates in full.
    bool crc_reused=false;
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    crc_reused=request_dma && dock_dma_rx::continuous() && dock_dma_rx::optimize_options().reuse_stream_crc && dock_dma_rx::last_body_crc_verified();
#endif
    const bool valid=crc_reused?link_validate_tile_metadata(tile_data,q):link_validate_tile_response(tile_data,q);
    if(valid && crc_reused) ++counters.tile_crc_reused;
    if(valid) for(unsigned i=0;i<1024;i++) words[i]=tile_data[8+2*i]|uint16_t(tile_data[9+2*i])<<8;
    counters.codec_us+=esp_timer_get_time()-codec_begin;
    if(!valid) return fail("tile_crc_or_metadata");
    return true;
}
namespace {
QueueProbe last_queue_probe;
struct QueuedTriangle { uint16_t words[10]; };
using TriangleQueue=queued_batch::Queue<QueuedTriangle,128>;
struct TriangleWorker {
    TriangleQueue queue;
    std::atomic<bool> closed{false},abort{false},done{false};
    bool coalesce=false;
    QueueProbe result;
};
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
void triangle_worker(void *arg) {
    auto &ctx=*static_cast<TriangleWorker *>(arg);
    TriangleQueue::Item items[64];
    uint16_t wire[640];
    while(!ctx.abort.load()) {
        auto n=ctx.queue.take(items,ctx.coalesce?64:1);
        // closed acquire orders the final enqueue; re-read after observing it.
        if(!n && ctx.closed.load()) {
            n=ctx.queue.take(items,ctx.coalesce?64:1);
            if(!n)break;
        }
        if(!n) {
            ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS(20));
            continue;
        }
        for(unsigned i=0;i<n;i++)std::copy_n(items[i].payload.words,10,wire+10*i);
        if(!triangles(wire,n)) {ctx.abort=true;break;}
        ctx.result.records+=n;++ctx.result.batches;
        ctx.result.max_batch=std::max(ctx.result.max_batch,unsigned(n));
        ctx.result.completed_ticket=items[n-1].ticket;
    }
    // Keep the task handle valid until the producer has ceased notifications.
    while(!ctx.closed.load())vTaskDelay(1);
    ctx.done.store(true,std::memory_order_release);
    // Producer may still be issuing its final notification after closed=true.
    // Keep the handle alive until it observes done and explicitly joins us.
    for(;;)vTaskSuspend(nullptr);
}
#endif
}
QueueProbe queued_probe_stats() {return last_queue_probe;}
struct FrameTileSlot {
    enum State { Free,Filling,Queued,Result,Failed };
    uint16_t *storage=nullptr;
    unsigned capacity=0,count=0;
    std::atomic<State> state{Free};
    uint32_t ticket=0;
};
struct FrameBatchQueue {
    struct Item { FrameTileSlot *tile_slot=nullptr;uint32_t ticket=0;bool close=false,end=false; };
    static_assert(sizeof(Item)==sizeof(void *)+8,"Tile queue must copy metadata only");
    QueueHandle_t jobs=nullptr;
    SemaphoreHandle_t completion=nullptr;
    TaskHandle_t owner=nullptr,worker=nullptr;
    std::atomic<bool> abort{false},failed{false},done{false};
    std::atomic<uint32_t> completed{0};
    std::atomic<uint32_t> ended{0};
    uint32_t submitted=0,generation=0;
    unsigned mode=0; // 0 frame boundary, 2 tile slot acquired (capacity fixed)
    unsigned requested_capacity=frame_batch_tile_max_triangles;
    FrameTileSlot slots[2];
    bool (*cancelled)(void *)=nullptr;
    void *context=nullptr;
    const char *owner_error=nullptr;
};
namespace {
#ifdef CONFIG_GPU_LAB_QUEUED_POLYGON
bool frame_batch_selected=true;
#else
bool frame_batch_selected=false;
#endif
std::atomic<FrameBatchQueue *> active_frame_batch{nullptr};
std::atomic<FrameBatchQueue *> cached_frame_batch{nullptr};
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
TickType_t frame_batch_wait() {return std::max<TickType_t>(1,pdMS_TO_TICKS(10));}
bool frame_batch_owned(FrameBatchQueue *q) {
    return q && !xPortInIsrContext() && active_frame_batch.load()==q && q->owner==xTaskGetCurrentTaskHandle() && busy();
}
bool frame_batch_cancel(FrameBatchQueue &q) {
    if(q.cancelled && q.cancelled(q.context)) {if(!q.owner_error)q.owner_error="frame_batch_cancelled";q.abort=true;}
    return q.abort.load();
}
bool frame_batch_cancel_bus_idle() {
    if(!armed() || !batch_confirmed.load() || !dock_dma_rx::warm_session())return false;
    // Reuse the existing OE/control/READY snapshot. GFX fixed route may keep
    // DATA mapped to TX while OE is OFF; bit0 (CPU DATA source) is MEM-only.
    const auto pins=mem_display_idle_snapshot();
    return (pins.failure_mask&~1u)==0;
}
void frame_batch_worker(void *argument) {
    auto &q=*static_cast<FrameBatchQueue *>(argument);
    FrameBatchQueue::Item item;
    for(;;) {
        if(xQueueReceive(q.jobs,&item,portMAX_DELAY)!=pdTRUE)continue;
        if(item.close)break;
        if(item.end) {
            q.ended.store(item.ticket,std::memory_order_release);
            xSemaphoreGive(q.completion);
            continue;
        }
        if(!q.abort.load()) {
            bool ok=true;
            if(item.tile_slot) {
                auto &slot=*item.tile_slot;
                ok=command(TRI_CLEAR,0x0042);
                for(unsigned offset=0;ok && !q.abort.load() && offset<slot.count;offset+=64)
                    ok=triangles(slot.storage+10*offset,std::min(64u,slot.count-offset));
                if(ok && !q.abort.load())ok=tile(0,slot.storage+10*slot.capacity);
                if(ok && !q.abort.load())slot.state.store(FrameTileSlot::Result,std::memory_order_release);
                else slot.state.store(FrameTileSlot::Failed,std::memory_order_release);
            } else ok=fail("frame_tile_invalid_job");
            if(!ok) {q.failed=true;q.abort=true;}
            else if(!q.abort.load())q.completed.store(item.ticket,std::memory_order_release);
        } else if(item.tile_slot) {
            item.tile_slot->state.store(FrameTileSlot::Failed,std::memory_order_release);
        }
        xSemaphoreGive(q.completion);
    }
    xSemaphoreGive(q.completion);
    q.done.store(true,std::memory_order_release);
    // The owner deletes this task after done. Never self-delete while a producer
    // might still use its handle. No context access occurs beyond this point.
    for(;;)vTaskSuspend(nullptr);
}
void frame_batch_release_cache() {
    auto *q=cached_frame_batch.exchange(nullptr);if(!q)return;
    FrameBatchQueue::Item close;close.close=true;
    while(xQueueSend(q->jobs,&close,frame_batch_wait())!=pdTRUE) {}
    while(!q->done.load(std::memory_order_acquire))xSemaphoreTake(q->completion,1);
    vTaskDelete(q->worker);vQueueDelete(q->jobs);vSemaphoreDelete(q->completion);
    for(auto &slot:q->slots)heap_caps_free(slot.storage);
    delete q;
}
#endif
}
bool set_frame_batch_queue(bool selected) {
    if(armed() || busy() || active_frame_batch.load()) {last_error="frame_batch_selection_requires_disarmed_idle";return false;}
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(!selected)frame_batch_release_cache();
#endif
    frame_batch_selected=selected;return true;
}
bool frame_batch_queue_enabled() {return frame_batch_selected;}
FrameQueueRuntime frame_batch_queue_runtime() {
    FrameQueueRuntime result;
    auto *q=cached_frame_batch.load();result.present=q!=nullptr;result.idle=!q;
#if configGENERATE_RUN_TIME_STATS && configUSE_TRACE_FACILITY && defined(CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER) && defined(CONFIG_FREERTOS_RUN_TIME_COUNTER_TYPE_U64)
    result.available=true;
    if(q && !active_frame_batch.load() && !xPortInIsrContext()) {
        TaskStatus_t status;
        vTaskGetInfo(q->worker,&status,pdFALSE,eInvalid);
        if(status.eCurrentState==eBlocked) {result.idle=true;result.worker_cpu_us=status.ulRunTimeCounter;}
    }
#endif
    return result;
}
FrameBatchQueue *frame_batch_queue_begin(bool (*cancelled)(void *),void *context) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(xPortInIsrContext() || !frame_batch_selected || !busy() || !armed() || !tx_selected || !use_tile || !use_batch || !batch_confirmed.load() || !dma_bulk_only || !dock_dma_rx::warm_session()) {last_error="frame_batch_requires_selected_warm_batch_frame";return nullptr;}
    if(active_frame_batch.load()) {last_error="frame_batch_owner_busy";return nullptr;}
    auto *q=cached_frame_batch.load();
    if(q) {
        FrameBatchQueue *expected=nullptr;
        if(!active_frame_batch.compare_exchange_strong(expected,q)) {last_error="frame_batch_owner_busy";return nullptr;}
        q->owner=xTaskGetCurrentTaskHandle();q->cancelled=cancelled;q->context=context;
        q->submitted=0;q->completed=0;q->abort=false;q->failed=false;q->owner_error=nullptr;
        q->mode=0;
        q->requested_capacity=frame_batch_tile_max_triangles;
        if(++q->generation==0)++q->generation;
        return q;
    }
    q=new(std::nothrow) FrameBatchQueue;
    if(!q) {last_error="frame_batch_allocation_failed";return nullptr;}
    q->owner=xTaskGetCurrentTaskHandle();q->cancelled=cancelled;q->context=context;
    q->generation=1;
    q->jobs=xQueueCreate(2,sizeof(FrameBatchQueue::Item));q->completion=xSemaphoreCreateBinary();
    FrameBatchQueue *expected=nullptr;
    if(!q->jobs || !q->completion || !active_frame_batch.compare_exchange_strong(expected,q)) {
        if(q->jobs)vQueueDelete(q->jobs);
        if(q->completion)vSemaphoreDelete(q->completion);
        delete q;last_error="frame_batch_resources_or_owner_busy";return nullptr;
    }
    if(xTaskCreatePinnedToCore(frame_batch_worker,"polygon_queue",8192,q,5,&q->worker,1)!=pdPASS) {
        active_frame_batch=nullptr;vQueueDelete(q->jobs);vSemaphoreDelete(q->completion);delete q;last_error="frame_batch_task_failed";return nullptr;
    }
    cached_frame_batch=q;
    return q;
#else
    (void)cancelled;(void)context;last_error="dma_rx_not_built";return nullptr;
#endif
}
bool frame_batch_queue_drain(FrameBatchQueue *q) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(!frame_batch_owned(q))return false;
    while(!frame_batch_cancel(*q)) {
        if(q->completed.load(std::memory_order_acquire)==q->submitted)return true;
        xSemaphoreTake(q->completion,frame_batch_wait());
    }
    return false;
#else
    (void)q;return false;
#endif
}
bool frame_batch_tile_capacity(FrameBatchQueue *q,unsigned max_records) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(!frame_batch_owned(q) || frame_batch_cancel(*q))return false;
    if(max_records>frame_batch_tile_max_triangles || q->mode!=0 || q->submitted || q->slots[0].state.load()!=FrameTileSlot::Free || q->slots[1].state.load()!=FrameTileSlot::Free) {
        q->owner_error="frame_tile_capacity_requires_boundary";q->abort=true;return false;
    }
    q->requested_capacity=max_records;return true;
#else
    (void)q;(void)max_records;return false;
#endif
}
FrameTileSlot *frame_batch_tile_acquire(FrameBatchQueue *q) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(!frame_batch_owned(q) || frame_batch_cancel(*q))return nullptr;
    if(!q->slots[0].storage || q->slots[0].capacity<q->requested_capacity || !q->slots[1].storage || q->slots[1].capacity<q->requested_capacity) {
        if(q->mode!=0 || q->submitted || q->slots[0].state.load()!=FrameTileSlot::Free || q->slots[1].state.load()!=FrameTileSlot::Free) {
            q->owner_error="frame_tile_growth_requires_boundary";q->abort=true;return nullptr;
        }
        for(auto &slot:q->slots) {heap_caps_free(slot.storage);slot.storage=nullptr;slot.capacity=0;}
        const size_t bytes=(10*q->requested_capacity+1024)*sizeof(uint16_t);
        for(auto &slot:q->slots) {slot.storage=static_cast<uint16_t *>(heap_caps_malloc(bytes,MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));slot.capacity=q->requested_capacity;}
        if(!q->slots[0].storage || !q->slots[1].storage) {
            for(auto &slot:q->slots) {heap_caps_free(slot.storage);slot.storage=nullptr;slot.capacity=0;}
            q->owner_error="frame_tile_internal_allocation_failed";q->abort=true;return nullptr;
        }
    }
    q->mode=2;
    for(auto &slot:q->slots)if(slot.state.load(std::memory_order_acquire)==FrameTileSlot::Free) {
        slot.state=FrameTileSlot::Filling;return &slot;
    }
    return nullptr;
#else
    (void)q;return nullptr;
#endif
}
uint16_t *frame_batch_tile_records(FrameTileSlot *slot) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    auto *q=active_frame_batch.load();
    if(!frame_batch_owned(q) || (slot!=&q->slots[0] && slot!=&q->slots[1]) || slot->state.load()!=FrameTileSlot::Filling)return nullptr;
    return slot->storage;
#else
    (void)slot;return nullptr;
#endif
}
bool frame_batch_tile_submit(FrameBatchQueue *q,FrameTileSlot *slot,unsigned count) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(!frame_batch_owned(q))return false;
    if(q->mode!=2 || (slot!=&q->slots[0] && slot!=&q->slots[1]) || slot->state.load()!=FrameTileSlot::Filling || count>slot->capacity || count>q->requested_capacity || q->submitted==UINT32_MAX) {
        q->owner_error="frame_tile_invalid_submission";q->abort=true;return false;
    }
    if(frame_batch_cancel(*q))return false;
    FrameBatchQueue::Item item;item.tile_slot=slot;item.ticket=q->submitted+1;
    slot->ticket=item.ticket;slot->count=count;slot->state=FrameTileSlot::Queued;
    while(!q->abort.load()) {
        if(xQueueSend(q->jobs,&item,frame_batch_wait())==pdTRUE) {q->submitted=item.ticket;return !frame_batch_cancel(*q);}
        if(frame_batch_cancel(*q))break;
    }
    return false;
#else
    (void)q;(void)slot;(void)count;return false;
#endif
}
const uint16_t *frame_batch_tile_wait(FrameBatchQueue *q,FrameTileSlot *slot) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(!frame_batch_owned(q) || q->mode!=2 || (slot!=&q->slots[0] && slot!=&q->slots[1]))return nullptr;
    while(!frame_batch_cancel(*q)) {
        const auto state=slot->state.load(std::memory_order_acquire);
        if(state==FrameTileSlot::Result)return slot->storage+10*slot->capacity;
        if(state!=FrameTileSlot::Queued)return nullptr;
        xSemaphoreTake(q->completion,frame_batch_wait());
    }
    return nullptr;
#else
    (void)q;(void)slot;return nullptr;
#endif
}
bool frame_batch_tile_release(FrameBatchQueue *q,FrameTileSlot *slot) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(!frame_batch_owned(q) || q->mode!=2 || (slot!=&q->slots[0] && slot!=&q->slots[1]) || slot->state.load(std::memory_order_acquire)!=FrameTileSlot::Result)return false;
    slot->state=FrameTileSlot::Free;return true;
#else
    (void)q;(void)slot;return false;
#endif
}
bool frame_batch_queue_end(FrameBatchQueue *&handle,bool abort) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    auto *q=handle;if(!frame_batch_owned(q))return false;
    // A generation change is a cooperative frame discard, not a link fault.
    // Preserve any earlier argument/allocation error instead of masking it.
    (void)frame_batch_cancel(*q);
    if(abort) {q->abort=true;if(!q->owner_error)q->owner_error="frame_batch_aborted";}
    if(!q->abort.load() && q->mode==2)for(auto &slot:q->slots)if(slot.state.load()!=FrameTileSlot::Free) {
        q->owner_error="frame_tile_unreleased_slot";q->abort=true;
    }
    if(!q->abort.load() && !frame_batch_queue_drain(q))q->abort=true;
    FrameBatchQueue::Item end;end.end=true;end.ticket=q->generation;
    // Cancellation only discards queued jobs; an in-flight transfer completes
    // or times out normally. No bus teardown races its driver cleanup.
    while(xQueueSend(q->jobs,&end,frame_batch_wait())!=pdTRUE) {}
    while(q->ended.load(std::memory_order_acquire)!=q->generation)xSemaphoreTake(q->completion,frame_batch_wait());
    const bool callback_cancelled=q->cancelled && q->cancelled(q->context);
    if(callback_cancelled) {if(!q->owner_error)q->owner_error="frame_batch_cancelled";q->abort=true;}
    const bool ok=!q->abort.load() && !q->failed.load();
    const bool transport_failed=q->failed.load();const char *reason=q->owner_error;
    bool accepted_pending=false;
    for(const auto &slot:q->slots)if(slot.state.load()==FrameTileSlot::Queued && slot.ticket<=q->submitted)accepted_pending=true;
    const bool pure_cancel=callback_cancelled && !transport_failed && (!reason || !std::strcmp(reason,"frame_batch_cancelled"));
    for(auto &slot:q->slots) {slot.state=FrameTileSlot::Free;slot.ticket=0;slot.count=0;}
    const bool keep_armed=pure_cancel && !accepted_pending && frame_batch_cancel_bus_idle();
    q->owner=nullptr;q->cancelled=nullptr;q->context=nullptr;
    active_frame_batch=nullptr;handle=nullptr;
    if(!ok && !transport_failed && !keep_armed)return fail(pure_cancel?"frame_batch_cancel_not_idle":reason?reason:"frame_batch_aborted");
    return ok;
#else
    (void)handle;(void)abort;return false;
#endif
}
bool queued_triangle_probe(unsigned count,bool coalesce,bool (*cancelled)(void *),void *context) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    last_queue_probe={};
    if(count<1 || count>1024 || !tx_selected || !use_tile || !use_batch || !dma_bulk_only || !dock_dma_rx::warm_session() || !begin_frame()) {last_error="queued_probe_requires_warm_tx_tile_batch";return false;}
    struct Guard {~Guard(){end_frame();}} guard;
    auto stop=[&](){return cancelled && cancelled(context);};
    uint16_t caps=0;
    if(stop())return fail("queued_probe_cancelled");
    if(!command(TRI_BATCH_CAPS,0,&caps))return false;
    if(caps!=0x0140)return fail("queued_probe_capability_required");
    // Prepare one identical ordered workload before the measured interval.
    static EXT_RAM_BSS_ATTR QueuedTriangle records[1024];
    static EXT_RAM_BSS_ATTR uint16_t color[1024],depth[1024],observed[1024];
    std::fill_n(color,1024,0x0042);std::fill_n(depth,1024,0);
    auto yield_at=esp_timer_get_time()+20000;
    for(unsigned i=0;i<count;i++) {
        if(stop())return fail("queued_probe_cancelled");
        auto cmd=triangle_scene[i%5];cmd.color^=uint16_t(i*73);
        for(unsigned v=0;v<3;v++){records[i].words[v*2]=uint16_t(cmd.v[v].x);records[i].words[v*2+1]=uint16_t(cmd.v[v].y);records[i].words[6+v]=cmd.v[v].z;}
        records[i].words[9]=cmd.color;
        triangle_reference_draw(&cmd,color,depth);
        if(esp_timer_get_time()>=yield_at){vTaskDelay(1);yield_at=esp_timer_get_time()+20000;}
    }
    if(!command(TRI_CLEAR,0x0042))return false;
    auto *ctx=new(std::nothrow) TriangleWorker;
    if(!ctx){last_error="queued_probe_allocation_failed";return false;}
    ctx->coalesce=coalesce;ctx->result.coalesced=coalesce;
    TaskHandle_t worker=nullptr;
    const auto begin=esp_timer_get_time();
    // Producer/API runs on core0. A core0 priority5 worker otherwise preempts
    // every submit and spins through the transaction, preventing accumulation.
    if(xTaskCreatePinnedToCore(triangle_worker,"link_queue",8192,ctx,5,&worker,1)!=pdPASS) {
        delete ctx;last_error="queued_probe_task_failed";return false;
    }
    bool cancelled_now=false;
    for(unsigned i=0;i<count;i++) {
        while(!ctx->abort.load() && !ctx->queue.submit(records[i])) {
            if(stop()){cancelled_now=true;ctx->abort=true;break;}
            vTaskDelay(1);
        }
        if(stop()){cancelled_now=true;ctx->abort=true;}
        if(ctx->abort.load())break;
        xTaskNotifyGive(worker);
    }
    ctx->closed=true;xTaskNotifyGive(worker);
    // No shared transport access or context destruction before worker exit.
    while(!ctx->done.load(std::memory_order_acquire)) {
        if(stop()){cancelled_now=true;ctx->abort=true;}
        vTaskDelay(1);
    }
    vTaskDelete(worker);
    last_queue_probe=ctx->result;last_queue_probe.elapsed_us=esp_timer_get_time()-begin;
    const bool aborted=ctx->abort.load();delete ctx;
    if(cancelled_now)return fail("queued_probe_cancelled");
    if(aborted)return false; // transport error already disarmed; never retry
    if(last_queue_probe.records!=count || last_queue_probe.completed_ticket!=count)return fail("queued_probe_completion_count");
    for(unsigned plane=0;plane<2;plane++) {
        if(stop())return fail("queued_probe_cancelled");
        if(!tile(uint8_t(plane),observed))return false;
        const auto *expected=plane?depth:color;
        for(unsigned i=0;i<1024;i++)if(observed[i]!=expected[i])return fail("queued_probe_cpu_reference_mismatch");
        last_queue_probe.verified_words+=1024;
    }
    return true;
#else
    (void)count;(void)coalesce;(void)cancelled;(void)context;
    last_error="dma_rx_not_built";return false;
#endif
}
bool tx_batch_probe(unsigned count,bool (*cancelled)(void *),void *context) {
#ifdef CONFIG_DOCK_EXPERIMENTAL_DMA_RX
    if(count<1 || count>64 || !tx_selected || !use_tile || !dma_bulk_only || !dock_dma_rx::warm_session() || !begin_frame()){last_error="batch_probe_requires_warm_continuous_tx_tile";return false;}
    struct Guard {~Guard(){end_frame();}} guard;
    auto stop=[&](){return cancelled && cancelled(context);};
    uint16_t caps=0;if(stop())return fail("batch_probe_cancelled");
    if(!command(TRI_BATCH_CAPS,0,&caps))return false;
    if(caps!=0x0140)return fail("batch_probe_capability_required");
    static EXT_RAM_BSS_ATTR uint16_t records[640],expected_color[1024],expected_depth[1024],observed[1024];
    std::fill_n(expected_color,1024,0x0042);std::fill_n(expected_depth,1024,0);
    auto yield_at=esp_timer_get_time()+20000;
    for(unsigned i=0;i<count;i++) {
        if(stop())return fail("batch_probe_cancelled");
        auto cmd=triangle_scene[i%5];cmd.color^=uint16_t(i*73);
        for(unsigned v=0;v<3;v++){records[i*10+v*2]=uint16_t(cmd.v[v].x);records[i*10+v*2+1]=uint16_t(cmd.v[v].y);records[i*10+6+v]=cmd.v[v].z;}
        records[i*10+9]=cmd.color;triangle_reference_draw(&cmd,expected_color,expected_depth);
        if(esp_timer_get_time()>=yield_at){vTaskDelay(1);yield_at=esp_timer_get_time()+20000;}
    }
    if(stop())return fail("batch_probe_cancelled");
    if(!command(TRI_CLEAR,0x0042))return false;
    uint8_t q[8],r[8];const auto begin=esp_timer_get_time();
    const auto before_tx=dock_dma_tx::counters();
    if(!start(TRI_BATCH,uint16_t(0x100|count),q,records,count))return false;
    const auto after_tx=dock_dma_tx::counters();const auto wire_bytes=10+20*count;
    if(after_tx.transmits-before_tx.transmits!=1 || after_tx.bytes-before_tx.bytes!=wire_bytes || after_tx.dma_bytes-before_tx.dma_bytes!=2*wire_bytes)return fail("batch_probe_actual_tx_dma_required");
    const auto rx_begin=esp_timer_get_time();if(!read_response(r,8,q))return fail("batch_probe_response_short");
    counters.rx_us+=esp_timer_get_time()-rx_begin;std::memcpy(last_trace.response,r,8);last_trace.response_bytes=8;
    finish();counters.bytes+=8;++counters.exchanges;counters.command_us+=esp_timer_get_time()-begin;
    if(!link_validate_response(r,q))return fail("batch_probe_response_crc_sequence");
    for(unsigned plane=0;plane<2;plane++) {
        if(stop())return fail("batch_probe_cancelled");
        if(!tile(uint8_t(plane),observed))return false;
        const auto *expected=plane?expected_depth:expected_color;
        for(unsigned i=0;i<1024;i++)if(observed[i]!=expected[i])return fail("batch_probe_cpu_reference_mismatch");
    }
    ++counters.batch_probe_count;counters.batch_probe_triangles+=count;counters.batch_probe_words+=2048;counters.batch_probe_last_bytes=wire_bytes;counters.batch_probe_last_dma_bytes=2*wire_bytes;
    return true;
#else
    (void)count;(void)cancelled;(void)context;return false;
#endif
}
bool tile_probe(unsigned count,bool (*cancelled)(void *),void *context) {
    if(!count || count>1000 || !use_tile || !begin_frame()) return false;
    struct Guard {~Guard(){end_frame();}} guard;
    auto send=[&](uint8_t op,uint16_t value) {if(cancelled && cancelled(context)) return fail("tile_probe_cancelled");return command(op,value);};
    static EXT_RAM_BSS_ATTR uint16_t observed[1024];
    fractal_config p{};p.dx=256;p.dy=256;p.cx=-3072;p.cy=512;p.limit=24;p.julia=1;
    const uint16_t shared[]={p.dx,p.dy,uint16_t(p.cx),uint16_t(p.cy),uint16_t(p.limit|(uint16_t(p.julia)<<8))};
    for(unsigned j=0;j<5;j++) {if(cancelled && cancelled(context)) return fail("tile_probe_cancelled");if(!send(FRACTAL_DX+j,shared[j])) return false;}
    auto yield_at=esp_timer_get_time()+20000;
    for(unsigned i=0;i<count;i++) {
        if(cancelled && cancelled(context)) return fail("tile_probe_cancelled");
        p.x0=int16_t(-8192+(i%8)*512);p.y0=int16_t(-4096+(i%4)*256);
        if(!send(FRACTAL_X0,uint16_t(p.x0)) || !send(FRACTAL_Y0,uint16_t(p.y0)) || !send(FRACTAL_DRAW,0)) return false;
        if(cancelled && cancelled(context)) return fail("tile_probe_cancelled");
        if(!tile(0,observed)) return false;
        for(unsigned y=0;y<32;y++) for(unsigned x=0;x<32;x++) if(observed[y*32+x]!=fractal_reference_pixel(&p,x,y,nullptr)) return fail("tile_probe_reference_mismatch");
        ++counters.probe_tiles;counters.probe_pixels+=1024;
        if(esp_timer_get_time()>=yield_at) {vTaskDelay(1);yield_at=esp_timer_get_time()+20000;}
    }
    return true;
}
bool echo(unsigned count) {
    if(busy() || !armed()) return false;
    for(unsigned i=0;i<count;++i) {
        uint16_t value=uint16_t(i*257u)^0xa55a,result;
        if(!command((i&1)?LINK_INVERT:LINK_ECHO,value,&result)) return false;
        if(result!=((i&1)?uint16_t(~value):value)) return fail("echo_payload_mismatch");
        if((i&31)==31) vTaskDelay(1);
    }
    return true;
}
bool begin_frame() {
    bool expected=false;
    if(!in_frame.compare_exchange_strong(expected,true)) return false;
#if HAVE_FAST_GPIO
    if(use_direct) fast_gpio_reset_stats();
#endif
    return true;
}
void end_frame() { in_frame=false; }
}
