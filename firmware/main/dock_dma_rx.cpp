#include <cstdio>
#include "link_profile_steps.hpp"
#include "dock_dma_rx.hpp"
#include "dock_dma_tx.hpp"
#include "dock_rx_clock_plan_sdk.hpp"
#include "esp_clk_tree.h"
#include "driver/parlio_dock_phase.h"
#include "driver/parlio_dock_counter.h"
#include <cstring>
#include <algorithm>
#include "dma_stream_queue.hpp"
#include "dma_optimize.hpp"
#include "../bringup/tab5/main/link_stream.h"
#include "driver/gpio.h"
#include "driver/parlio_rx.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "esp_rom_gpio.h"
#include "esp_timer.h"
#include "soc/gpio_sig_map.h"
#include "soc/gpio_struct.h"
#include "soc/parlio_periph.h"
#include "soc/soc_caps.h"
#include "hal/parlio_ll.h"
#include "hal/gpio_ll.h"
// IDF5.5.2's C header joins a string and CONFIG_IDF_TARGET without whitespace.
// Scope the SDK lexical warning here; keep this module's own warnings enabled.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wliteral-suffix"
#include "esp_private/periph_ctrl.h"
#pragma GCC diagnostic pop
#include "esp_rom_sys.h"
#include "strip_scan.hpp"
#include "strip_dma.hpp"
#include "copy_rest.hpp"
#include "ready_sleep.hpp"
#include "crc32_fast.hpp"
#include <optional>

#if !CONFIG_IDF_TARGET_ESP32P4 || SOC_PARLIO_GROUPS!=1 || SOC_PARLIO_RX_UNITS_PER_GROUP!=1
#error "This experimental clock remap is specific to the single ESP32-P4 PARLIO RX unit"
#endif

namespace dock_dma_rx {
namespace {
static_assert(PARLIO_LL_RX_MAX_CLK_INT_DIV==0x100 && PARLIO_LL_RX_MAX_CLK_FRACT_DIV==0x100,"Retest pinned P4 clock planner when SDK bounds change");
constexpr gpio_num_t clock_pin=GPIO_NUM_16;
constexpr gpio_num_t data_pins[8]={GPIO_NUM_18,GPIO_NUM_19,GPIO_NUM_5,GPIO_NUM_3,
                                  GPIO_NUM_4,GPIO_NUM_2,GPIO_NUM_48,GPIO_NUM_47};
constexpr std::size_t dma_size=2176,dma_alignment=128;
constexpr std::int64_t timeout_us=50000;
static_assert(mem_capture_max%dma_alignment==0,"MEM capture buffer must be 128-byte granular");
struct State {
    parlio_rx_unit_handle_t rx=nullptr;
    parlio_rx_delimiter_handle_t short_delimiter=nullptr,row_delimiter=nullptr,tile_delimiter=nullptr,ring_delimiter=nullptr;
    parlio_rx_delimiter_handle_t expected_delimiter=nullptr;
    std::uint8_t *payload=nullptr;
    std::size_t payload_capacity=0;
    std::uint32_t frequency=0;
    dock_dma_clock::Plan clock{};
    esp_err_t error=ESP_OK;
    std::int64_t elapsed_us=0,recreate_us=0;
    std::size_t debug_received_bytes=0;
    bool debug_recreated=false;
    bool rx_enabled=false,busy=false,warmed=false;
    std::size_t mem_length=0;
    bool debug_warm_done=false;
    std::size_t debug_warm_bytes=0;
    std::int64_t debug_warm_us=0;
    std::int64_t debug_flush_us=0;
    std::uint32_t debug_flush_clocks=0;
    bool debug_core_reset=false,debug_apb_reset=false,exclusive_group=false,debug_group_verified=false;
    std::uint32_t debug_write_bits_before=0,debug_write_bits_after=0;
    std::uint32_t debug_read_bits_before=0,debug_read_bits_after=0;
    int debug_flush_ready_before=-1,debug_flush_ready_after=-1;
    int debug_flush_clock_before=-1,debug_flush_clock_after=-1;
    volatile bool received=false,event_valid=false;
    std::atomic<bool> spin_done{false};
    volatile std::size_t received_bytes=0;
    const char *debug_stage="not_configured";
    int debug_ready=-1,debug_clock=-1;
    bool debug_rx_done=false;
    std::uint8_t snapshot[dma_size]{};
    std::size_t snapshot_size=0;
    esp_err_t snapshot_result=ESP_OK;
};
static DRAM_ATTR State state;
static bool mem_retain=false,mem_rx_only_reset=false,mem_full_apb_restore_tx=false,mem_compact_restore_guard=false,mem_fault=false;
static bool mem_owned_payload_selected=false;
static std::uint64_t mem_reuses=0;
static std::atomic<std::uint32_t> mem_isr_callbacks{0};
static bool mem_trace_selected=false;
static DRAM_ATTR MemTrace mem_trace_data;
static std::atomic<std::uint32_t> mem_trace_mask{0};
void IRAM_ATTR mem_trace_record(MemTraceStage stage){
    if(!mem_trace_selected || !mem_trace_data.enabled || !state.mem_length)return;
    auto &p=mem_trace_data.points[unsigned(stage)];
    p.time_us32=std::uint32_t(esp_timer_get_time());
    p.wr_bits=PARL_IO.rx_st0.rx_fifo_wr_bit_cnt;p.rd_bits=PARL_IO.rx_st1.rx_fifo_rd_bit_cnt;p.rx_count=PARL_IO.rx_st0.rx_cnt;
    p.bitlen=PARL_IO.rx_data_cfg.rx_bitlen;p.sw_en=PARL_IO.rx_mode_cfg.rx_sw_en;p.start=PARL_IO.rx_start_cfg.rx_start;
    p.core_reset=HP_SYS_CLKRST.hp_rst_en2.reg_rst_en_parlio_rx;p.fifo_reset=PARL_IO.fifo_cfg.rx_fifo_srst;
    p.clock_enabled=HP_SYS_CLKRST.peri_clk_ctrl117.reg_parlio_rx_clk_en;p.reg_update=PARL_IO.reg_update.rx_reg_update;p.irq_raw=PARL_IO.int_raw.val;
    mem_trace_mask.fetch_or(1u<<unsigned(stage),std::memory_order_release);
}
void IRAM_ATTR mem_trace_before_start(void *){mem_trace_record(MemTraceStage::BeforeStart);}
void mem_trace_begin(std::size_t length,std::size_t capacity){
    if(!mem_trace_selected){mem_trace_data.enabled=false;mem_trace_mask.store(0,std::memory_order_relaxed);return;}
    const auto old_mask=mem_trace_mask.load(std::memory_order_acquire);
    const bool old_eof=mem_trace_data.enabled && (old_mask&(1u<<unsigned(MemTraceStage::EofCallback)));
    const auto previous=mem_trace_data.points[unsigned(MemTraceStage::EofCallback)];
    const auto serial=mem_trace_data.serial+1;
    mem_trace_data={};mem_trace_mask.store(0,std::memory_order_relaxed);
    mem_trace_data.enabled=mem_trace_selected;mem_trace_data.serial=serial;
    if(!mem_trace_selected)return;
    mem_trace_data.previous_eof_valid=old_eof;if(old_eof)mem_trace_data.previous_eof=previous;
    mem_trace_data.requested=length;mem_trace_data.mounted=capacity;
    mem_trace_record(MemTraceStage::ReadBegin);
}
static PhaseStats phases;
static dma_optimize::Options opt;
static const std::uint8_t *view_body=nullptr;
static std::size_t view_length=0;
static bool view_request=false;
static bool body_crc_verified=false; // set only after the stream parser verified the whole TILE body
static dock_rx_phase::State phase;
static EXT_RAM_BSS_ATTR std::uint8_t failed_window[dma_stream::window_bytes];
static std::uint8_t failed_request[8]{};
static std::size_t failed_window_size=0;
static std::uint64_t failed_window_begin=0;
static std::atomic<bool> failed_window_valid{false};
bool apply_sample_phase(){parlio_ll_rx_set_sample_clock_edge(&PARL_IO,phase.positive?PARLIO_SAMPLE_EDGE_POS:PARLIO_SAMPLE_EDGE_NEG);return parlio_dock_phase_matches(phase.positive,PARL_IO.rx_clk_cfg.rx_clk_i_inv,PARL_IO.rx_clk_cfg.rx_clk_o_inv);}
bool completed_sample_phase(){phase.completed_i=PARL_IO.rx_clk_cfg.rx_clk_i_inv;phase.completed_o=PARL_IO.rx_clk_cfg.rx_clk_o_inv;phase.completed_verified=parlio_rx_unit_dock_phase_verified(state.rx) && parlio_dock_phase_matches(phase.positive,phase.completed_i,phase.completed_o);return phase.completed_verified;}
static bool continuous_policy=false;
// The task finds the CRC-checked reply header early and publishes where the body ends;
// the ISR closes the capture with the block that contains that byte. This decides only
// when to stop: acceptance still needs the full body CRC and a unique match.
static DRAM_ATTR std::atomic<bool> header_close{true}; // changed only while disarmed
static DRAM_ATTR std::atomic<bool> body_end_known{false};
static DRAM_ATTR std::atomic<std::uint32_t> body_end{0}; // modulo-2^32 stream position
// Nonzero while a strip is received: the capture may then span this many bytes.
static DRAM_ATTR std::atomic<std::uint32_t> strip_budget{0};
static std::uint32_t crc_cycles=0; // of the strip in progress
static std::uint32_t timed_crc(std::uint32_t crc,const std::uint8_t *p,std::size_t n) {
    const auto begin=esp_cpu_get_cycle_count();crc=crc32_fast::update(crc,p,n);
    crc_cycles+=esp_cpu_get_cycle_count()-begin;return crc;
}
using StripDecoder=strip_rle::Decoder<timed_crc>;
static std::uint32_t timed_copy(std::uint32_t crc,std::uint8_t *out,const std::uint8_t *p,std::size_t n) {
    const auto begin=esp_cpu_get_cycle_count();crc=crc32_fast::copy(crc,out,p,n);
    crc_cycles+=esp_cpu_get_cycle_count()-begin;return crc;
}
using StripScanner=strip_rle::Scanner<timed_crc,timed_copy>;
using StripBands=strip_band::Writer<strip_dma::Engine>;
static void strip_service(); // keeps the receiver's DMA ring moving
struct StripSink {
    std::uint8_t *out;std::size_t length;std::uint16_t *units;
    std::size_t scanned=0,got=0;std::uint32_t crc=0;std::uint8_t trailer[4]{};unsigned trailer_bytes=0;
    std::uint64_t matched=0;bool found=false,refused=false;
    // Compact replies: the decoder finds the end. After an impossible token the end is unknown;
    // then the reply is clocked out until READY falls, and counts as damaged.
    StripDecoder *decoder=nullptr;bool abandoned=false;
    StripScanner *scanner=nullptr;std::uint8_t *raw=nullptr;std::size_t raw_room=0; // or: only keep the tokens
    StripBands *bands=nullptr; // null: the CPU writes the picture itself
    std::uint32_t take_cycles=0;
    bool compact() const {return decoder || scanner;}
    // Bytes between two looks at the DMA ring. 64 bytes can become 16 KB of pixels; bytes that
    // are only kept take less time than their block took to arrive.
    std::size_t step() const {return scanner?dma_stream::block_bytes:64;}
    bool failed() const {return scanner?scanner->failed():decoder->failed();} // compact only: one of the two is set
    unsigned missing() const {return scanner?unsigned(scanner->missing()):unsigned(decoder->missing());}
    std::size_t body() const {return scanner?std::size_t(scanner->length()):decoder?std::size_t(decoder->length()):length+4;}
    bool complete() const {return compact()?found && (abandoned || (scanner?scanner->complete():decoder->complete())):trailer_bytes==4;} // the decoder is reused
    bool verified() const {
        if(bands && bands->lost())return false; // the bytes may be right, the picture is not
        if(scanner)return !abandoned && scanner->verified();
        if(decoder)return !abandoned && decoder->verified();
        std::uint32_t sent;std::memcpy(&sent,trailer,4);return complete() && sent==crc;
    }
    void begin(const std::uint8_t *header) {
        const auto pixels=std::uint32_t(length/2);const auto begun=esp_cpu_get_cycle_count();
        if(scanner)scanner->begin(raw,raw_room,pixels,header);
        else if(!decoder)crc=crc32_fast::update(0,header,6);
        else if(bands)decoder->begin(reinterpret_cast<std::uint16_t *>(bands->band()),pixels,header,std::uint32_t(bands->room()/2));
        else decoder->begin(reinterpret_cast<std::uint16_t *>(out),pixels,header);
        take_cycles+=esp_cpu_get_cycle_count()-begun; // as in take(): a part of it is counted as CRC
    }
    void take(const std::uint8_t *p,std::size_t n) {
        link_steps::Clocks clocks(link_steps::totals.take_clocks);const auto begun=esp_cpu_get_cycle_count();consume(p,n);take_cycles+=esp_cpu_get_cycle_count()-begun;
    }
    void consume(const std::uint8_t *p,std::size_t n) {
        if(scanner) {scanner->take(p,n);return;}
        if(decoder) {
            if(bands)bands->take(*decoder,p,n,strip_service);
            else decoder->take(p,n);
            return;
        }
        if(bands) {const auto used=bands->take(crc32_fast::copy,crc,p,n,strip_service);got+=used;p+=used;n-=used;}
        const auto pixels=std::min(n,length-got);
        if(pixels) {crc=crc32_fast::copy(crc,out+got,p,pixels);got+=pixels;p+=pixels;n-=pixels;}
        for(;n && trailer_bytes<4;--n)trailer[trailer_bytes++]=*p++;
    }
};
static char compact_note[160]="none";
static strip_dma::Engine strip_engine; // its owner: read_strip, or expand_strip with engine_taken
// For the other core, while the first one is taken. (On the AHB controller its copies took too long.)
static strip_dma::Engine second_engine;static std::atomic<bool> two_copies{true};
static std::atomic_flag engine_taken[2]={ATOMIC_FLAG_INIT,ATOMIC_FLAG_INIT};
static StripSink *strip_sink=nullptr; // owned by read_strip, task context only
struct StreamState {
    dma_stream::Queue queue;
    std::uint8_t window[dma_stream::window_bytes]{};
    std::atomic<std::uint32_t> partial{0},eof{0},copied{0},overruns{0},order{0},lost{0},fifo{0},timeouts{0},packets{0},fatal{0};
    std::atomic<std::uint32_t> last_window{0},last_offset{0},parser_result{0};
    std::atomic<std::uint32_t> epoch_start{0},ready_latch{0},capture_stops{0},ready_stops{0},budget_stops{0},late_bytes{0},stop_reason{0},stop_offset{0};
    std::atomic<bool> capture_closed{false},ready_seen{false},crc_candidate{false};
    std::atomic<bool> started{false},window_active{false},failure_captured{false};
    std::atomic<std::uint32_t> timing[dma_stream::TIMING_COUNT]{},last_active_isr{0};
    struct Trace {std::atomic<std::uint32_t> serial{0},enter{0},duration{0},producer{0},data_offset{0},first{0},last{0};} trace[32];
    std::uint32_t loss_history[32][7]{};
    parlio_rx_dock_snapshot_t loss_hardware{},stopped_hardware{};
    std::uint8_t loss_head[128]{},loss_tail[128]{};std::uint32_t loss_head_bytes=0,loss_tail_bytes=0;
    dma_stream::AbsoluteConsumer consumer;
    std::uint64_t fence=0,snapshot_read_absolute=0,last_end_absolute=0,last_window_absolute=0,copied_total=0,session_id=0;
    std::uint32_t snapshot_read_local=0,copied_previous=0,session_origin=0;
    std::int64_t codec_us=0;
};
static DRAM_ATTR StreamState stream;
static std::uint8_t *stream_ring=nullptr;
static void release_payload() {if(state.payload!=stream_ring)heap_caps_free(state.payload);}
static_assert(configSUPPORT_STATIC_ALLOCATION==1,"Continuous stream wait requires static FreeRTOS allocation");
static DRAM_ATTR StaticSemaphore_t stream_data_ready_storage;
// Created in task context before partial callbacks can run; immutable/app-life
// afterwards, so ISR never races a mutable task handle or semaphore deletion.
static DRAM_ATTR SemaphoreHandle_t stream_data_ready=nullptr;
// A strip reader polls the DMA on its own core, so its replies cost the other core nothing.
static DRAM_ATTR volatile bool stream_polling=false;
static void strip_service() {if(stream_polling)(void)parlio_rx_dock_poll(state.rx);}
bool IRAM_ATTR signal_stream_data_ready() {
    BaseType_t higher_priority_woken=pdFALSE;
    if(stream_data_ready && !stream_polling)xSemaphoreGiveFromISR(stream_data_ready,&higher_priority_woken);
    return higher_priority_woken==pdTRUE;
}
static_assert(dma_stream::capture_budget+dma_stream::late_reserve==dma_stream::Queue::capacity);
static dma_activity::Counts activity;
static portMUX_TYPE activity_lock=portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE start_lease_lock=portMUX_INITIALIZER_UNLOCKED;
static parlio_rx_dock_layout_t last_layout{};
static dma_stream::Stats clock_snapshot;
static std::uint32_t requested_origin=0;
// whole: also every descriptor of the ring. They are written when it is mounted, never while it turns.
bool capture_layout_clock(bool whole=true) {
    parlio_rx_dock_layout_t layout;
    if(whole && !parlio_rx_dock_layout(state.rx,&layout))return false;
    dma_stream::Stats clock;
    clock.clock_source_selector=HP_SYS_CLKRST.peri_clk_ctrl117.reg_parlio_rx_clk_src_sel;
    clock.clock_divider=HP_SYS_CLKRST.peri_clk_ctrl117.reg_parlio_rx_clk_div_num+1;
    clock.clock_numerator=HP_SYS_CLKRST.peri_clk_ctrl118.reg_parlio_rx_clk_div_numerator;
    clock.clock_denominator=HP_SYS_CLKRST.peri_clk_ctrl118.reg_parlio_rx_clk_div_denominator;
    const auto source=clock.clock_source_selector==0?40000000u:clock.clock_source_selector==2?160000000u:0u;
    if(source){const std::uint64_t denominator=clock.clock_denominator?clock.clock_denominator:1;clock.clock_actual_hz=(std::uint64_t(source)*denominator)/(std::uint64_t(clock.clock_divider)*denominator+clock.clock_numerator);}
    clock.clock_verified=source==state.clock.source_hz && dock_dma_clock::same_divider(state.clock,clock.clock_divider,clock.clock_numerator,clock.clock_denominator) && clock.clock_actual_hz==state.clock.sdk_actual_hz;
    phase.receive_i=PARL_IO.rx_clk_cfg.rx_clk_i_inv;phase.receive_o=PARL_IO.rx_clk_cfg.rx_clk_o_inv;
    phase.receive_verified=parlio_rx_unit_dock_phase_verified(state.rx) && parlio_dock_phase_matches(phase.positive,phase.receive_i,phase.receive_o);
    clock.clock_verified=clock.clock_verified && phase.receive_verified;
    portENTER_CRITICAL(&activity_lock);if(whole)last_layout=layout;clock_snapshot=clock;portEXIT_CRITICAL(&activity_lock);
    if(!dma_stream::scaled)return true;
    if(!clock.clock_verified)return false;
    if(!whole)return true;
    if(!layout.mounted)return layout.allocated==dma_stream::ring_nodes;
    if(layout.allocated!=dma_stream::ring_nodes || layout.node_count!=dma_stream::ring_nodes || !layout.linked || !layout.contiguous || layout.total_bytes!=dma_stream::ring_bytes)return false;
    for(unsigned i=0;i<dma_stream::ring_nodes;i++)if(layout.sizes[i]!=dma_stream::block_bytes)return false;
    return true;
}
void publish_cursor_snapshot() {
    portENTER_CRITICAL(&activity_lock);
    stream.snapshot_read_absolute=stream.consumer.absolute;stream.snapshot_read_local=stream.consumer.local;
    const auto copied=stream.copied.load(std::memory_order_acquire);stream.copied_total=parlio_dock_extend_counter(stream.copied_total,stream.copied_previous,copied);stream.copied_previous=copied;
    portEXIT_CRITICAL(&activity_lock);
}

void add(dma_activity::Index index,std::uint64_t amount=1) {
    portENTER_CRITICAL(&activity_lock);activity.value[index]+=amount;portEXIT_CRITICAL(&activity_lock);
}
esp_err_t module_cache_sync(void *address,std::size_t size,int flags) {
    const bool c2m=(flags&ESP_CACHE_MSYNC_FLAG_DIR_C2M)!=0;
    add(c2m?dma_activity::CACHE_C2M_CALLS:dma_activity::CACHE_M2C_CALLS);
    add(c2m?dma_activity::CACHE_C2M_BYTES:dma_activity::CACHE_M2C_BYTES,size);
    const auto result=esp_cache_msync(address,size,flags);
    if(result!=ESP_OK) add(dma_activity::CACHE_ERRORS);
    return result;
}
struct PhaseTimer {
    std::uint64_t &counter;
    std::int64_t started=esp_timer_get_time();
    explicit PhaseTimer(std::uint64_t &value):counter(value) {}
    ~PhaseTimer() {counter+=static_cast<std::uint64_t>(esp_timer_get_time()-started);}
};
// Bounded IRQ-enabled spin on the callback completion flag. The public
// wait_all_done always follows, so this never replaces the driver completion.
void spin_for_completion() {
    const auto r=dma_optimize::bounded_spin([]{return state.spin_done.load(std::memory_order_acquire);},[]{return esp_timer_get_time();},opt.spin_budget_us);
    if(!r.attempted) return;
    add(dma_activity::SPIN_ATTEMPTS);add(dma_activity::SPIN_US,r.elapsed_us);add(r.hit?dma_activity::SPIN_HITS:dma_activity::SPIN_EXCEEDED);
}

std::uint32_t IRAM_ATTR time32() {return static_cast<std::uint32_t>(esp_timer_get_time());}
void IRAM_ATTR atomic_max(std::atomic<std::uint32_t> &field,std::uint32_t value) {
    auto old=field.load(std::memory_order_relaxed);
    while(value>old && !field.compare_exchange_weak(old,value,std::memory_order_relaxed)) {}
}
void begin_active_window() {
    stream.last_active_isr.store(0);stream.timing[dma_stream::LAST_ACTIVE_GAP_MAX_US].store(0);stream.timing[dma_stream::LAST_FIRST_CALLBACK_US].store(0);
    stream.timing[dma_stream::ACTIVE_BEGIN_US32].store(time32());stream.window_active.store(true,std::memory_order_release);
}
void IRAM_ATTR finish_callback(std::uint32_t serial,std::uint32_t entered) {
    const auto elapsed=time32()-entered;atomic_max(stream.timing[dma_stream::ISR_SERVICE_MAX_US],elapsed);
    auto &trace=stream.trace[(serial-1)%32];trace.duration.store(elapsed,std::memory_order_relaxed);trace.serial.store(serial*2,std::memory_order_release);
}
bool IRAM_ATTR finish_stream_callback(std::uint32_t serial,std::uint32_t entered) {
    const bool woken=signal_stream_data_ready();
    finish_callback(serial,entered); // Include the wake signal in callback timing.
    return woken;
}
void capture_stream_loss(const link_stream *parser) {
    if(stream.failure_captured.load(std::memory_order_acquire)) return;
    stream.timing[dma_stream::LOSS_CAPTURE_US32].store(time32());
    if(parser) {
        stream.timing[dma_stream::LOSS_WINDOW_SIZE].store(parser->window_size);stream.timing[dma_stream::LOSS_WINDOW_BASE].store(parser->window_base);
        const auto n=std::min<std::size_t>(parser->window_size,128);
        portENTER_CRITICAL(&activity_lock);stream.loss_head_bytes=n;stream.loss_tail_bytes=n;
        if(n) {std::memcpy(stream.loss_head,stream.window,n);std::memcpy(stream.loss_tail,stream.window+parser->window_size-n,n);}
        portEXIT_CRITICAL(&activity_lock);
    }
    parlio_rx_dock_snapshot_t hardware{};parlio_rx_dock_snapshot(state.rx,&hardware);
    const auto total=stream.partial.load(std::memory_order_acquire);const auto first=total>32?total-31:1;
    std::uint32_t history[32][7]{};unsigned row=0;
    for(auto n=first;n<=total;n++,row++) {
        auto &entry=stream.trace[(n-1)%32];const auto before=entry.serial.load(std::memory_order_acquire);
        if(before!=n*2) continue;
        history[row][0]=n;history[row][1]=entry.enter.load();history[row][2]=entry.duration.load();history[row][3]=entry.producer.load();history[row][4]=entry.data_offset.load();history[row][5]=entry.first.load();history[row][6]=entry.last.load();
        if(entry.serial.load(std::memory_order_acquire)!=before) history[row][0]=0;
    }
    portENTER_CRITICAL(&activity_lock);stream.loss_hardware=hardware;stream.stopped_hardware={};std::memcpy(stream.loss_history,history,sizeof(history));portEXIT_CRITICAL(&activity_lock);
    stream.failure_captured.store(true,std::memory_order_release);
}
bool IRAM_ATTR receive_done(parlio_rx_unit_handle_t,const parlio_rx_event_data_t *event,void *context) {
    mem_isr_callbacks.fetch_add(1,std::memory_order_relaxed);
    auto *s=static_cast<State *>(context);
    if(continuous_policy) {stream.eof.fetch_add(1,std::memory_order_relaxed);return false;}
    if(s->mem_length)mem_trace_record(MemTraceStage::EofCallback);
    s->received_bytes=event->recv_bytes;
    s->event_valid=event->delimiter==s->expected_delimiter && event->data==s->payload;
    s->received=true;
    s->spin_done.store(true,std::memory_order_release);
    return false;
}
bool IRAM_ATTR receive_partial(parlio_rx_unit_handle_t,const parlio_rx_event_data_t *event,void *) {
    const auto entered=time32();const auto serial=stream.partial.fetch_add(1,std::memory_order_relaxed)+1;
    auto &trace=stream.trace[(serial-1)%32];trace.serial.store(serial*2-1,std::memory_order_relaxed);trace.enter.store(entered);trace.producer.store(stream.queue.write.load());
    const auto address=reinterpret_cast<std::uintptr_t>(event->data),base=reinterpret_cast<std::uintptr_t>(state.payload);
    const auto offset=address>=base && address<base+dma_stream::ring_bytes?std::uint32_t(address-base):UINT32_MAX;
    std::uint32_t first=0,last=0;if(offset<=dma_stream::ring_bytes-dma_stream::block_bytes && event->recv_bytes==dma_stream::block_bytes) {std::memcpy(&first,event->data,4);std::memcpy(&last,static_cast<const std::uint8_t *>(event->data)+dma_stream::block_bytes-4,4);}
    trace.data_offset.store(offset);trace.first.store(first);trace.last.store(last);
    if(stream.window_active.load(std::memory_order_acquire)) {
        const auto previous=stream.last_active_isr.exchange(entered,std::memory_order_relaxed);
        const auto gap=entered-(previous?previous:stream.timing[dma_stream::ACTIVE_BEGIN_US32].load());
        if(!previous) {
            // Setup/first publication is separate from successive callback gaps.
            stream.timing[dma_stream::LAST_FIRST_CALLBACK_US].store(gap);atomic_max(stream.timing[dma_stream::FIRST_CALLBACK_MAX_US],gap);
        } else {
            atomic_max(stream.timing[dma_stream::ACTIVE_GAP_MAX_US],gap);atomic_max(stream.timing[dma_stream::LAST_ACTIVE_GAP_MAX_US],gap);
            const auto ring_budget_us=(std::uint64_t(dma_stream::ring_bytes)*1000000+state.frequency-1)/state.frequency;
            const auto block_period_us=(std::uint64_t(dma_stream::block_bytes)*1000000+state.frequency-1)/state.frequency;
            const auto buffer_lease_us=(std::uint64_t(dma_stream::ring_bytes-dma_stream::block_bytes)*1000000+state.frequency-1)/state.frequency;
            if(gap>block_period_us)stream.timing[dma_stream::GAP_GT_BLOCK_PERIOD_COUNT].fetch_add(1,std::memory_order_relaxed);
            if(gap>buffer_lease_us)stream.timing[dma_stream::GAP_GT_BUFFER_LEASE_COUNT].fetch_add(1,std::memory_order_relaxed);
            if(gap>ring_budget_us) stream.timing[dma_stream::GAP_GT_RING_BUDGET_COUNT].fetch_add(1,std::memory_order_relaxed);
        }
    }
    if(stream.fatal.load(std::memory_order_relaxed)) {stream.lost.fetch_add(event->recv_bytes,std::memory_order_relaxed);stream.crc_candidate.store(false,std::memory_order_release);return finish_stream_callback(serial,entered);}
    const auto produced=stream.queue.write.load(std::memory_order_relaxed);
    if(event->recv_bytes!=dma_stream::block_bytes || event->delimiter!=state.ring_delimiter || event->data!=state.payload+produced%dma_stream::ring_bytes) {
        stream.order.fetch_add(1,std::memory_order_relaxed);stream.lost.fetch_add(event->recv_bytes,std::memory_order_relaxed);stream.crc_candidate.store(false,std::memory_order_release);stream.fatal.store(1,std::memory_order_release);return finish_stream_callback(serial,entered);
    }
    if(!stream.queue.push(event->data,event->recv_bytes)) {
        stream.overruns.fetch_add(1,std::memory_order_relaxed);stream.lost.fetch_add(event->recv_bytes,std::memory_order_relaxed);stream.crc_candidate.store(false,std::memory_order_release);stream.fatal.store(1,std::memory_order_release);return finish_stream_callback(serial,entered);
    }
    stream.copied.fetch_add(event->recv_bytes,std::memory_order_relaxed);
    const auto after=produced+std::uint32_t(event->recv_bytes);
    if(stream.capture_closed.load(std::memory_order_acquire)) stream.late_bytes.fetch_add(event->recv_bytes,std::memory_order_relaxed);
    else if(stream.window_active.load(std::memory_order_acquire)) {
        const auto epoch_bytes=after-stream.epoch_start.load(std::memory_order_relaxed);
        const bool latched=stream.ready_seen.load(std::memory_order_relaxed);
        const bool ready_low=gpio_ll_get_level(&GPIO,GPIO_NUM_45)==0;
        const auto budget=strip_budget.load(std::memory_order_acquire);
        const auto decision=budget?(epoch_bytes>=budget?dma_stream::LeaseDecision::StopBudget:dma_stream::LeaseDecision::Continue):
            dma_stream::lease_decision(epoch_bytes,latched,ready_low,stream.crc_candidate.load(std::memory_order_acquire));
        const bool body_complete=body_end_known.load(std::memory_order_acquire) && std::int32_t(after-body_end.load(std::memory_order_relaxed))>=0;
        if(body_complete || decision==dma_stream::LeaseDecision::StopReadyTail || decision==dma_stream::LeaseDecision::StopBudget) {
            // Public soft-delimiter API takes a mutex; only this LL bit write
            // is used in ISR. Keep RX_START, clock, DMA and descriptors alive.
            parlio_ll_rx_start_soft_recv(&PARL_IO,false);
            stream.window_active.store(false,std::memory_order_release);
            stream.stop_reason.store(body_complete?3u:decision==dma_stream::LeaseDecision::StopReadyTail?1u:2u,std::memory_order_relaxed);stream.stop_offset.store(after,std::memory_order_relaxed);
            stream.timing[dma_stream::ISR_STOP_US32].store(time32(),std::memory_order_relaxed);stream.timing[dma_stream::ISR_STOP_EPOCH_BYTES].store(epoch_bytes,std::memory_order_relaxed);
            stream.capture_stops.fetch_add(1,std::memory_order_relaxed);
            if(body_complete) {} else if(decision==dma_stream::LeaseDecision::StopReadyTail) stream.ready_stops.fetch_add(1,std::memory_order_relaxed);else stream.budget_stops.fetch_add(1,std::memory_order_relaxed);
            stream.capture_closed.store(true,std::memory_order_release);
        } else if(decision==dma_stream::LeaseDecision::LatchReady) {stream.ready_latch.store(after,std::memory_order_relaxed);stream.ready_seen.store(true,std::memory_order_release);}
    }
    return finish_stream_callback(serial,entered);
}
esp_err_t pins_input() {
    std::uint64_t mask=1ULL<<clock_pin;
    for(auto pin:data_pins) mask|=1ULL<<pin;
    gpio_config_t config{};config.pin_bit_mask=mask;config.mode=GPIO_MODE_INPUT;
    config.pull_up_en=GPIO_PULLUP_DISABLE;config.pull_down_en=GPIO_PULLDOWN_DISABLE;
    config.intr_type=GPIO_INTR_DISABLE;
    return gpio_config(&config);
}
esp_err_t clock_gpio_low() {
    esp_err_t result=gpio_set_level(clock_pin,0);
    if(continuous_policy) stream.timing[dma_stream::UNMAP_BEGIN_US32].store(time32());
    esp_rom_gpio_connect_out_signal(clock_pin,SIG_GPIO_OUT_IDX,false,false);
    if(continuous_policy) stream.timing[dma_stream::UNMAP_END_US32].store(time32());
    const auto direction=gpio_set_direction(clock_pin,GPIO_MODE_OUTPUT);
    return result!=ESP_OK?result:direction;
}
esp_err_t stop_transfer(bool restore_clock) {
    stream.crc_candidate.store(false,std::memory_order_release);
    esp_err_t first=ESP_OK;
    if(state.rx_enabled) {
        if(state.expected_delimiter)
            first=parlio_rx_soft_delimiter_start_stop(state.rx,state.expected_delimiter,false);
        add(dma_activity::DISABLE_CALLS);
        const auto result=parlio_rx_unit_disable(state.rx);
        if(continuous_policy) stream.window_active.store(false,std::memory_order_release);
        if(first==ESP_OK) first=result;
        if(result==ESP_OK) state.rx_enabled=false;
    }
    if(restore_clock) {
        const auto result=clock_gpio_low();if(first==ESP_OK) first=result;
    }
    return first;
}
esp_err_t release_context() {
    if(state.rx_enabled) return ESP_ERR_INVALID_STATE;
    if(state.rx) {const auto e=parlio_del_rx_unit(state.rx);if(e!=ESP_OK)return e;add(dma_activity::UNIT_DELETES);state.rx=nullptr;}
    if(state.short_delimiter) {const auto e=parlio_del_rx_delimiter(state.short_delimiter);if(e!=ESP_OK)return e;add(dma_activity::DELIMITER_DELETES);state.short_delimiter=nullptr;}
    if(state.row_delimiter) {const auto e=parlio_del_rx_delimiter(state.row_delimiter);if(e!=ESP_OK)return e;add(dma_activity::DELIMITER_DELETES);state.row_delimiter=nullptr;}
    if(state.tile_delimiter) {const auto e=parlio_del_rx_delimiter(state.tile_delimiter);if(e!=ESP_OK)return e;add(dma_activity::DELIMITER_DELETES);state.tile_delimiter=nullptr;}
    if(state.ring_delimiter) {const auto e=parlio_del_rx_delimiter(state.ring_delimiter);if(e!=ESP_OK)return e;add(dma_activity::DELIMITER_DELETES);state.ring_delimiter=nullptr;}
    stream.started.store(false);
    stream.crc_candidate.store(false,std::memory_order_release);
    if(state.payload) {release_payload();add(dma_activity::PAYLOAD_FREES);state.payload=nullptr;}
    state.frequency=0;state.expected_delimiter=nullptr;state.warmed=false;state.exclusive_group=false;state.mem_length=0;
    return ESP_OK;
}
int remaining_ms(std::int64_t deadline) {
    const auto remaining=deadline-esp_timer_get_time();
    return remaining>0?static_cast<int>((remaining+999)/1000):0;
}
bool mem_group_safe(){
    if(!state.rx)return false;
    if(!mem_rx_only_reset && !mem_full_apb_restore_tx)return parlio_rx_unit_dock_exclusive(state.rx);
    const auto *tx=dock_dma_tx::mem_idle_unit_base();
    // rx_first may create RX before the first TX. Existing exclusive ownership
    // is sufficient then; any allocated non-idle/foreign TX makes it fail.
    return tx?parlio_rx_unit_dock_idle_pair(state.rx,tx):parlio_rx_unit_dock_exclusive(state.rx);
}
esp_err_t mem_select_sample_edge(){
    const auto edge=phase.positive?PARLIO_SAMPLE_EDGE_POS:PARLIO_SAMPLE_EDGE_NEG;
    const auto *tx=(mem_rx_only_reset||mem_full_apb_restore_tx)?dock_dma_tx::mem_idle_unit_base():nullptr;
    return tx?parlio_rx_unit_dock_sample_edge_pair(state.rx,tx,edge):parlio_rx_unit_dock_sample_edge(state.rx,edge);
}
esp_err_t mem_flush_update_ack(){
    if(!state.frequency)return ESP_ERR_INVALID_STATE;
    // The SDK's RX update helper spins indefinitely. This explicit policy
    // checks a deadline and blocks on scheduler ticks if the normal short
    // acknowledgement has not arrived. Tick wake latency can exceed the budget.
    const auto deadline=esp_timer_get_time()+2000;
    PARL_IO.reg_update.rx_reg_update=1;
    const auto settle_us=std::max<std::uint32_t>(2,(2000000u+state.frequency-1)/state.frequency);
    esp_rom_delay_us(settle_us);
    while(PARL_IO.reg_update.rx_reg_update){
        if(esp_timer_get_time()>=deadline)return ESP_ERR_TIMEOUT;
        vTaskDelay(1);
    }
    return ESP_OK;
}
esp_err_t flush_fifo_running_clock_impl(const parlio_dock_pair_guard_t *guard) {
    state.debug_group_verified=guard?parlio_rx_unit_dock_guard_valid(state.rx,*guard):mem_group_safe();
    if(state.rx_enabled || !state.exclusive_group || !state.debug_group_verified) return ESP_ERR_INVALID_STATE;
    const auto started=esp_timer_get_time();
    state.debug_flush_us=0;state.debug_flush_clocks=0;state.debug_core_reset=false;state.debug_apb_reset=false;
    state.debug_write_bits_before=PARL_IO.rx_st0.rx_fifo_wr_bit_cnt;
    state.debug_read_bits_before=PARL_IO.rx_st1.rx_fifo_rd_bit_cnt;
    state.debug_write_bits_after=0;state.debug_read_bits_after=0;
    state.debug_flush_ready_after=-1;state.debug_flush_clock_before=-1;state.debug_flush_clock_after=-1;
    state.debug_flush_ready_before=gpio_get_level(GPIO_NUM_45);
    auto result=gpio_input_enable(clock_pin);
    if(result!=ESP_OK) return result;
    state.debug_flush_clock_before=gpio_get_level(clock_pin);
    if(state.debug_flush_ready_before!=1 || state.debug_flush_clock_before!=1)
        return ESP_ERR_INVALID_STATE;
    // Unmap the clock output before any internal flush clocks. Holding GPIO
    // HIGH throughout cannot advance the FPGA's DIR=1 response. Input paths
    // on data pins and READY are unchanged.
    result=gpio_set_level(clock_pin,1);
    if(result!=ESP_OK) return result;
    result=gpio_set_direction(clock_pin,GPIO_MODE_INPUT_OUTPUT);
    if(result!=ESP_OK) return result;
    // Known working full-APB per-response baseline; retain cached allocations.
    // Shared-group reset requires explicit and verified exclusivity.
    if(!state.clock.valid())return ESP_ERR_INVALID_STATE;
    const auto divider=dock_dma_clock::restore_divider(state.clock);
    const auto source=state.frequency==500000?PARLIO_CLK_SRC_XTAL:PARLIO_CLK_SRC_PLL_F160M;
    if((guard?parlio_rx_unit_dock_sample_edge_guarded(state.rx,*guard,phase.positive?PARLIO_SAMPLE_EDGE_POS:PARLIO_SAMPLE_EDGE_NEG):mem_select_sample_edge())!=ESP_OK)return ESP_ERR_INVALID_STATE;
    state.debug_group_verified=guard?parlio_rx_unit_dock_guard_valid(state.rx,*guard):mem_group_safe();
    if(!state.debug_group_verified) return ESP_ERR_INVALID_STATE;
    mem_trace_record(MemTraceStage::BeforeReset);
    PERIPH_RCC_ATOMIC() {
        parlio_ll_rx_enable_clock(&PARL_IO,false);
        parlio_ll_enable_bus_clock(0,true);
        if(!mem_rx_only_reset){parlio_ll_reset_register(0);}
        parlio_ll_rx_set_clock_source(&PARL_IO,source);
        parlio_ll_rx_set_clock_div(&PARL_IO,&divider);
    }
    if(!mem_rx_only_reset){add(dma_activity::APB_RESETS);state.debug_apb_reset=true;}
    if(mem_full_apb_restore_tx){
        // APB reset remains mandatory; restore only the disabled owned TX's
        // immutable hardware profile. Shared HP ctrl118 RX fields must survive.
        if(guard){
            hp_sys_clkrst_peri_clk_ctrl117_reg_t before117{};before117.val=HP_SYS_CLKRST.peri_clk_ctrl117.val;
            hp_sys_clkrst_peri_clk_ctrl118_reg_t before118{};before118.val=HP_SYS_CLKRST.peri_clk_ctrl118.val;
            const auto rx_phase=PARL_IO.rx_clk_cfg.val;
            result=dock_dma_tx::mem_restore_after_apb(guard);
            if(result!=ESP_OK){state.debug_stage="full_apb_tx_restore_failed";return result;}
            hp_sys_clkrst_peri_clk_ctrl117_reg_t after117{};after117.val=HP_SYS_CLKRST.peri_clk_ctrl117.val;
            hp_sys_clkrst_peri_clk_ctrl118_reg_t after118{};after118.val=HP_SYS_CLKRST.peri_clk_ctrl118.val;
            if(before117.reg_parlio_rx_clk_src_sel!=after117.reg_parlio_rx_clk_src_sel||before117.reg_parlio_rx_clk_div_num!=after117.reg_parlio_rx_clk_div_num||before118.reg_parlio_rx_clk_div_numerator!=after118.reg_parlio_rx_clk_div_numerator||before118.reg_parlio_rx_clk_div_denominator!=after118.reg_parlio_rx_clk_div_denominator||PARL_IO.rx_clk_cfg.val!=rx_phase){state.debug_stage="tx_restore_changed_rx";return ESP_ERR_INVALID_STATE;}
        }else{
            const auto rx_source=HP_SYS_CLKRST.peri_clk_ctrl117.reg_parlio_rx_clk_src_sel;
            const auto rx_integer=HP_SYS_CLKRST.peri_clk_ctrl117.reg_parlio_rx_clk_div_num;
            const auto rx_num=HP_SYS_CLKRST.peri_clk_ctrl118.reg_parlio_rx_clk_div_numerator;
            const auto rx_den=HP_SYS_CLKRST.peri_clk_ctrl118.reg_parlio_rx_clk_div_denominator;
            const auto rx_phase=PARL_IO.rx_clk_cfg.val;
            result=dock_dma_tx::mem_restore_after_apb();
            if(result!=ESP_OK){state.debug_stage="full_apb_tx_restore_failed";return result;}
            if(HP_SYS_CLKRST.peri_clk_ctrl117.reg_parlio_rx_clk_src_sel!=rx_source||HP_SYS_CLKRST.peri_clk_ctrl117.reg_parlio_rx_clk_div_num!=rx_integer||HP_SYS_CLKRST.peri_clk_ctrl118.reg_parlio_rx_clk_div_numerator!=rx_num||HP_SYS_CLKRST.peri_clk_ctrl118.reg_parlio_rx_clk_div_denominator!=rx_den||PARL_IO.rx_clk_cfg.val!=rx_phase){state.debug_stage="tx_restore_changed_rx";return ESP_ERR_INVALID_STATE;}
        }
    }
    // TRM v1.3 56.5.2: APB is startup-only; inter-frame RX Core/FIFO
    // resets remain. Only the explicit retained owned-pair policy takes this.

    // P4 LL explicitly requires two Core/AHB clocks for asynchronous FIFO
    // reset synchronization. Resetting a stopped clock leaves old FIFO data.
    // The owned engine is stopped and output unmapped; software enable may persist.
    // Never start a dummy DMA or software data reception during flushing.
    parlio_ll_rx_set_soft_recv_mode(&PARL_IO);
    parlio_ll_rx_start_soft_recv(&PARL_IO,false);
    if(mem_rx_only_reset){
        // Request configuration synchronization with SW_EN=0 before internal
        // flush clocks. Whether SW_EN is shadowed is a qualification hypothesis.
        // The later receive has its own delimiter UPDATE with SW_EN=1.
        mem_trace_record(MemTraceStage::BeforeFlushUpdate);
        const auto updated=mem_flush_update_ack();
        mem_trace_record(MemTraceStage::AfterFlushUpdate);
        if(updated!=ESP_OK){state.debug_stage="flush_update_ack_failed";return updated;}
    }
    // Preserve the physically validated full-reset baseline clock sequence.
    if(mem_rx_only_reset)parlio_ll_rx_start(&PARL_IO,true);
    PERIPH_RCC_ATOMIC() { parlio_ll_rx_enable_clock(&PARL_IO,true); }
    if(!mem_rx_only_reset)parlio_ll_rx_start(&PARL_IO,true);
    // rx_start must be true so the sampling clock domain is actually running;
    // SW validation remains false and no GDMA transaction is mounted.
    constexpr std::uint32_t hold_clocks=16,release_clocks=16;
    const auto hold_us=(hold_clocks*1000000ULL+state.frequency-1)/state.frequency;
    const auto release_us=(release_clocks*1000000ULL+state.frequency-1)/state.frequency;
    // Reset both FIFO and the RX-only Core domain for this experimental
    // inter-frame flush. TRM v0.7 section 61.5.2 explicitly prescribes clock
    // OFF before clearing RX_START; the public driver's stop order is valid.
    // This is the same RX-only reset bit used by parlio_ll_rx_reset_clock();
    // the source/divider selectors are separate HP_SYS_CLKRST registers.
    PERIPH_RCC_ATOMIC() { (void)__DECLARE_RCC_ATOMIC_ENV; HP_SYS_CLKRST.hp_rst_en2.reg_rst_en_parlio_rx=1; }
    add(dma_activity::CORE_RESETS);mem_trace_record(MemTraceStage::CoreAsserted);
    if(!mem_rx_only_reset){mem_trace_record(MemTraceStage::BeforeFifoAssert);PARL_IO.fifo_cfg.rx_fifo_srst=1;add(dma_activity::FIFO_RESETS);mem_trace_record(MemTraceStage::FifoAsserted);}
    esp_rom_delay_us(static_cast<std::uint32_t>(hold_us));
    PERIPH_RCC_ATOMIC() { (void)__DECLARE_RCC_ATOMIC_ENV; HP_SYS_CLKRST.hp_rst_en2.reg_rst_en_parlio_rx=0; }
    mem_trace_record(MemTraceStage::CoreReleased);
    if(!mem_rx_only_reset){PARL_IO.fifo_cfg.rx_fifo_srst=0;mem_trace_record(MemTraceStage::FifoReleased);}
    // Core reset may clear START. In the explicit RX-only policy, finish
    // Core reset before independently synchronizing the FIFO reset below.
    if(mem_rx_only_reset){PERIPH_RCC_ATOMIC(){parlio_ll_rx_enable_clock(&PARL_IO,false);}}
    // Re-establish every RX mode used by this module after the Core reset.
    // receive() later reinstalls the selected24/90-byte delimiter and EOF.
    parlio_ll_rx_set_bus_width(&PARL_IO,8);
    parlio_ll_rx_enable_clock_gating(&PARL_IO,false);
    parlio_ll_rx_set_soft_recv_mode(&PARL_IO);
    parlio_ll_rx_start_soft_recv(&PARL_IO,false);
    phase.before_i=PARL_IO.rx_clk_cfg.rx_clk_i_inv;phase.before_o=PARL_IO.rx_clk_cfg.rx_clk_o_inv;
    phase.reset_verified=apply_sample_phase();phase.reset_i=PARL_IO.rx_clk_cfg.rx_clk_i_inv;phase.reset_o=PARL_IO.rx_clk_cfg.rx_clk_o_inv;
    if(!phase.reset_verified)return ESP_ERR_INVALID_STATE;
    parlio_ll_rx_set_bit_pack_order(&PARL_IO,PARLIO_BIT_PACK_ORDER_LSB);
    parlio_ll_rx_enable_timeout(&PARL_IO,false);
    // Re-establish START with clocks OFF after Core reset, before the
    // release synchronization interval (explicit policy only).
    if(mem_rx_only_reset){PERIPH_RCC_ATOMIC(){parlio_ll_rx_enable_clock(&PARL_IO,false);}}
    parlio_ll_rx_start(&PARL_IO,true);
    if(mem_rx_only_reset){PERIPH_RCC_ATOMIC(){parlio_ll_rx_enable_clock(&PARL_IO,true);}}
    if(mem_rx_only_reset){
        // No live GDMA or SW validation; physical CLK remains unmapped HIGH.
        // Give the restarted Core domain time to run before a separate FIFO
        // assert/deassert interval. Simultaneous Core/FIFO reset does not prove
        // FIFO synchronization if Core reset removed START.
        esp_rom_delay_us(static_cast<std::uint32_t>(hold_us));
        mem_trace_record(MemTraceStage::BeforeFifoAssert);
        PARL_IO.fifo_cfg.rx_fifo_srst=1;add(dma_activity::FIFO_RESETS);mem_trace_record(MemTraceStage::FifoAsserted);
        esp_rom_delay_us(static_cast<std::uint32_t>(hold_us));
        PARL_IO.fifo_cfg.rx_fifo_srst=0;mem_trace_record(MemTraceStage::FifoReleased);
    }
    esp_rom_delay_us(static_cast<std::uint32_t>(release_us));
    state.debug_core_reset=true;
    if(!mem_rx_only_reset)parlio_ll_rx_start(&PARL_IO,false);
    PERIPH_RCC_ATOMIC() { parlio_ll_rx_enable_clock(&PARL_IO,false); }
    if(mem_rx_only_reset)parlio_ll_rx_start(&PARL_IO,false);
    mem_trace_record(MemTraceStage::FlushStopped);
    state.clock.restore_verified=dock_dma_clock::same_divider(state.clock,HP_SYS_CLKRST.peri_clk_ctrl117.reg_parlio_rx_clk_div_num+1,HP_SYS_CLKRST.peri_clk_ctrl118.reg_parlio_rx_clk_div_numerator,HP_SYS_CLKRST.peri_clk_ctrl118.reg_parlio_rx_clk_div_denominator);
    if(!state.clock.restore_verified)return ESP_ERR_INVALID_STATE;
    state.debug_flush_clocks=(mem_rx_only_reset?3*hold_clocks:hold_clocks)+release_clocks;
    state.debug_write_bits_after=PARL_IO.rx_st0.rx_fifo_wr_bit_cnt;
    state.debug_read_bits_after=PARL_IO.rx_st1.rx_fifo_rd_bit_cnt;
    state.debug_flush_ready_after=gpio_get_level(GPIO_NUM_45);
    state.debug_flush_clock_after=gpio_get_level(clock_pin);
    state.debug_flush_us=esp_timer_get_time()-started;
    return state.debug_flush_ready_after==1 && state.debug_flush_clock_after==1 ? ESP_OK:ESP_ERR_INVALID_STATE;
}

esp_err_t flush_fifo_running_clock(){
    if(!mem_compact_restore_guard)return flush_fifo_running_clock_impl(nullptr);
    // The driver checks idle once before any GPIO/register mutation, retains
    // RX mutex for this synchronous scope, and invalidates proof on all exits.
    return parlio_rx_unit_dock_owned_operation(state.rx,dock_dma_tx::mem_owned_unit_base(),
        [](parlio_dock_pair_guard_t guard,void *)->esp_err_t{return flush_fifo_running_clock_impl(&guard);},nullptr);
}

void IRAM_ATTR connect_clock_output() {
    if(continuous_policy) stream.timing[dma_stream::MUX_BEGIN_US32].store(time32());
    esp_rom_gpio_connect_out_signal(clock_pin,
        parlio_periph_signals.groups[0].rx_units[0].clk_out_sig,true,false);
    if(continuous_policy) stream.timing[dma_stream::MUX_END_US32].store(time32());
}
esp_err_t prepare_clock(bool connect=true) {
    // GPIO direction first: enabling GPIO output resets output routing.
    // The internal sample clock is stopped; software enable may persist.
    // The caller must raise CLK while DIR=0 and READY=1, then enter DIR=1
    // with CLK already HIGH. Raising it here would consume the first FPGA
    // response byte before the DMA sampling clock starts.
    auto result=gpio_input_enable(clock_pin);
    if(result!=ESP_OK) return result;
    if(gpio_get_level(clock_pin)!=1) return ESP_ERR_INVALID_STATE;
    result=gpio_set_level(clock_pin,1);
    if(result!=ESP_OK) return result;
    result=gpio_set_direction(clock_pin,GPIO_MODE_INPUT_OUTPUT);
    if(result!=ESP_OK) return result;
    // NEG0 leaves the peripheral's native idle clock LOW. Matrix inversion
    // presents HIGH at the pad, matching the caller's idle level without an
    // uncaptured rising edge. Native falling samples are physical rising.
    if(connect) connect_clock_output();
    return ESP_OK;
}
} // namespace

esp_err_t select_stream_origin(std::uint32_t origin) {
    if((origin && !continuous_policy) || state.busy || state.rx || state.payload || (origin!=0 && origin!=0xfffff000u))return ESP_ERR_INVALID_STATE;
    requested_origin=origin;return ESP_OK;
}
std::uint32_t stream_origin(){return requested_origin;}
bool owns_pair(const void *tx_base) {return stream.started.load() && state.rx && parlio_rx_unit_dock_pair(state.rx,tx_base);}
bool warm_session() {return continuous_policy && stream.started.load() && state.rx_enabled && !PARL_IO.rx_mode_cfg.rx_sw_en && GPIO.func_out_sel_cfg[clock_pin].out_sel==SIG_GPIO_OUT_IDX;}
// mem_length==0: the GFX contexts (24/90/2074-byte delimiters, 2176-byte payload). mem_length>0: MEM probe one-shot
// context with a single delimiter of exactly mem_length bytes (payload rounded up to 128), never reused.
static esp_err_t configure_impl(std::uint32_t frequency,bool exclusive_group,std::size_t mem_length) {
    PhaseTimer timing(phases.configure_us);
    if(state.busy) return state.error=ESP_ERR_INVALID_STATE;
    if(mem_fault)return state.error=ESP_ERR_INVALID_STATE;
    if(mem_length && (continuous_policy || mem_length<24 || mem_length>mem_capture_max)) return state.error=ESP_ERR_INVALID_STATE;
    if(mem_retain && mem_length && state.rx && state.payload){
        if(state.rx_enabled || state.mem_length || state.frequency!=frequency || !state.tile_delimiter ||
           !parlio_rx_unit_dock_idle(state.rx))return state.error=ESP_ERR_INVALID_STATE;
        const auto result=parlio_rx_soft_delimiter_dock_length(state.rx,state.tile_delimiter,mem_length);
        if(result!=ESP_OK){mem_fault=true;return state.error=result;}
        state.mem_length=mem_length;state.expected_delimiter=nullptr;++mem_reuses;
        return state.error=ESP_OK;
    }
    if(mem_length && (state.rx||state.payload))return state.error=ESP_ERR_INVALID_STATE;
    if(mem_retain && !mem_length)return state.error=ESP_ERR_INVALID_STATE;
    if((continuous_policy && !dma_stream::continuous_rate(frequency)) || !rounded_frequency_hz(frequency) || !exclusive_group) return state.error=ESP_ERR_INVALID_ARG;
    if(state.rx || state.payload)
        return state.error=(configured() && state.frequency==frequency ? ESP_OK : ESP_ERR_INVALID_STATE);
    state.exclusive_group=exclusive_group;
    const auto planned_clock=clock_plan(frequency);if(!planned_clock.valid())return state.error=ESP_ERR_INVALID_ARG;
    state.clock=planned_clock;state.clock.driver_verified=false;state.clock.restore_verified=false;
    state.debug_stage="configure_payload";state.frequency=frequency;state.debug_received_bytes=0;state.debug_recreated=false;state.recreate_us=0;
    state.warmed=false;state.debug_warm_done=false;state.debug_warm_bytes=0;state.debug_warm_us=0;
    state.payload_capacity=mem_length?(mem_retain?mem_capture_max:((mem_length+dma_alignment-1)/dma_alignment)*dma_alignment):(continuous_policy?dma_stream::ring_bytes:dma_size);
    // The continuous ring is one big internal block: allocated once and kept, because a
    // fragmented heap could refuse it at the next arm.
    if(continuous_policy) {
#ifdef ESP_PLATFORM
        // Reserved at link time: after the UI has started no free block of this size is left.
        alignas(128) static std::uint8_t ring[dma_stream::ring_bytes];stream_ring=ring;
#else
        if(!stream_ring)stream_ring=static_cast<std::uint8_t *>(heap_caps_aligned_alloc(dma_alignment,dma_stream::ring_bytes,MALLOC_CAP_INTERNAL|MALLOC_CAP_DMA|MALLOC_CAP_8BIT));
#endif
        state.payload=stream_ring;
        if(state.payload)std::memset(state.payload,0,dma_stream::ring_bytes);
    } else state.payload=static_cast<std::uint8_t *>(heap_caps_aligned_calloc(
        dma_alignment,1,state.payload_capacity,MALLOC_CAP_INTERNAL|MALLOC_CAP_DMA|MALLOC_CAP_8BIT));
    if(!state.payload) { shutdown();return state.error=ESP_ERR_NO_MEM; }
    if(continuous_policy)stream.queue.bytes=state.payload; // read in place, no second copy
    ++phases.allocation_count;add(dma_activity::PAYLOAD_ALLOCATIONS);
    auto result=module_cache_sync(state.payload,state.payload_capacity,ESP_CACHE_MSYNC_FLAG_DIR_C2M);
    if(result!=ESP_OK) { shutdown();return state.error=result; }
    parlio_rx_unit_config_t config{};
    config.trans_queue_depth=1;config.max_recv_size=state.payload_capacity;config.data_width=8;
    if(continuous_policy && dma_stream::scaled){config.dock_block_size=dma_stream::block_bytes;config.dock_node_count=dma_stream::ring_nodes;}
    // The RX integer divider is at most256.500kHz uses40MHz XTAL/80;
    //1/2/5/8/10/16/20MHz use160MHz PLL divided by160/80/32/20/16/10/8.
    config.clk_src=frequency==500000?PARLIO_CLK_SRC_XTAL:PARLIO_CLK_SRC_PLL_F160M;
    config.exp_clk_freq_hz=frequency;config.clk_in_gpio_num=GPIO_NUM_NC;
    // Leave clock output unmapped during configuration. read() attaches it
    // only when its caller already owns an armed DIR=1,READY=1 response.
    config.clk_out_gpio_num=GPIO_NUM_NC;config.valid_gpio_num=GPIO_NUM_NC;
    config.flags.free_clk=true;
    for(auto &pin:config.data_gpio_nums) pin=GPIO_NUM_NC;
    for(unsigned i=0;i<8;i++) config.data_gpio_nums[i]=data_pins[i];
    state.debug_stage="configure_rx";
    result=parlio_new_rx_unit(&config,&state.rx);
    if(result!=ESP_OK) { shutdown();return state.error=result; }
    add(dma_activity::UNIT_ALLOCATIONS);
    state.debug_group_verified=mem_group_safe();
    if(!state.debug_group_verified) { shutdown();return state.error=ESP_ERR_INVALID_STATE; }
    state.clock.driver_verified=dock_dma_clock::same_divider(state.clock,HP_SYS_CLKRST.peri_clk_ctrl117.reg_parlio_rx_clk_div_num+1,HP_SYS_CLKRST.peri_clk_ctrl118.reg_parlio_rx_clk_div_numerator,HP_SYS_CLKRST.peri_clk_ctrl118.reg_parlio_rx_clk_div_denominator);
    if(!state.clock.driver_verified || mem_select_sample_edge()!=ESP_OK){shutdown();return state.error=ESP_ERR_INVALID_STATE;}
    phase.configured_verified=apply_sample_phase();if(!phase.configured_verified){shutdown();return state.error=ESP_ERR_INVALID_STATE;}
    if(continuous_policy && !stream_data_ready) {
        stream_data_ready=xSemaphoreCreateBinaryStatic(&stream_data_ready_storage);
        if(!stream_data_ready) {shutdown();return state.error=ESP_ERR_NO_MEM;}
    }
    parlio_rx_event_callbacks_t callbacks{};callbacks.on_receive_done=receive_done;
    if(continuous_policy) callbacks.on_partial_receive=receive_partial;
    result=parlio_rx_unit_register_event_callbacks(state.rx,&callbacks,&state);
    if(result!=ESP_OK) { shutdown();return state.error=result; }
    parlio_rx_soft_delimiter_config_t delimiter{};
    delimiter.sample_edge=phase.positive?PARLIO_SAMPLE_EDGE_POS:PARLIO_SAMPLE_EDGE_NEG;
    delimiter.bit_pack_order=PARLIO_BIT_PACK_ORDER_LSB;
    if(continuous_policy) {
        // The hardware counts at most 65535 bytes to an end mark. In an endless reception the mark
        // means nothing, but it must fall on the end of a block.
        delimiter.eof_data_len=dma_stream::ring_bytes>65535?dma_stream::ring_bytes/2:dma_stream::ring_bytes;
        result=parlio_new_rx_soft_delimiter(&delimiter,&state.ring_delimiter);
        if(result!=ESP_OK) {shutdown();return state.error=result;}
        add(dma_activity::DELIMITER_ALLOCATIONS);
        stream.queue.reset();stream.queue.write.store(requested_origin);stream.queue.read.store(requested_origin);stream.consumer.reset(requested_origin);
        portENTER_CRITICAL(&activity_lock);stream.session_origin=requested_origin;stream.snapshot_read_absolute=requested_origin;stream.snapshot_read_local=requested_origin;stream.last_end_absolute=0;stream.last_window_absolute=0;++stream.session_id;portEXIT_CRITICAL(&activity_lock);
        stream.fatal.store(0);stream.fence=requested_origin;stream.started.store(false);stream.window_active.store(false);stream.failure_captured.store(false);stream.crc_candidate.store(false,std::memory_order_release);
        state.debug_stage="configured_continuous";return state.error=ESP_OK;
    }
    if(mem_length) {
        if(mem_trace_selected){result=parlio_rx_unit_dock_start_observer(state.rx,mem_trace_before_start,nullptr);if(result!=ESP_OK){shutdown();return state.error=result;}}
        delimiter.eof_data_len=mem_length;
        result=parlio_new_rx_soft_delimiter(&delimiter,&state.tile_delimiter);
        if(result!=ESP_OK) { shutdown();return state.error=result; }
        add(dma_activity::DELIMITER_ALLOCATIONS);
        state.mem_length=mem_length;state.debug_stage="configured_mem";return state.error=ESP_OK;
    }
    delimiter.eof_data_len=24;
    result=parlio_new_rx_soft_delimiter(&delimiter,&state.short_delimiter);
    if(result!=ESP_OK) { shutdown();return state.error=result; }
    add(dma_activity::DELIMITER_ALLOCATIONS);
    delimiter.eof_data_len=90;
    result=parlio_new_rx_soft_delimiter(&delimiter,&state.row_delimiter);
    if(result!=ESP_OK) { shutdown();return state.error=result; }
    add(dma_activity::DELIMITER_ALLOCATIONS);
    delimiter.eof_data_len=2074;
    result=parlio_new_rx_soft_delimiter(&delimiter,&state.tile_delimiter);
    if(result!=ESP_OK) { shutdown();return state.error=result; }
    add(dma_activity::DELIMITER_ALLOCATIONS);
    state.debug_stage="configured";return state.error=ESP_OK;
}

esp_err_t configure(std::uint32_t frequency,bool exclusive_group) {return configure_impl(frequency,exclusive_group,0);}
esp_err_t mem_capture_begin(std::uint32_t frequency,std::size_t length) {return configure_impl(frequency,true,length);}
// One finite capture of state.mem_length bytes. Same register/clock sequence as read(): flush (CLK and READY must be HIGH),
// attach the internal master clock to CLK, soft-delimiter, receive, wait EOF, stop (CLK restored to a GPIO output LOW).
// The stopped DMA memory is ALWAYS copied to out (diagnostic bytes on failure, validated by the caller on success);
// *received is the EOF event byte count (0 when no EOF arrived). No retry.
// The retained finite-MEM payload is CPU-read-only after its allocation-time
// C2M prime. Omitting zero also avoids creating dirty cache lines before DMA.
// Post-stop M2C/copy and exact EOF/CRC validation remain unchanged.
esp_err_t mem_prepare_capture_payload(std::size_t capacity){
    if(!state.payload || !capacity || capacity>state.payload_capacity)return ESP_ERR_INVALID_SIZE;
    if(mem_retain && mem_owned_payload_selected && state.mem_length)return ESP_OK;
    std::memset(state.payload,0,capacity);add(dma_activity::PAYLOAD_ZERO_BYTES,capacity);
    return module_cache_sync(state.payload,capacity,ESP_CACHE_MSYNC_FLAG_DIR_C2M);
}
esp_err_t mem_capture_read(std::uint8_t *out,std::size_t length,std::size_t *received) {
    if(received)*received=0;
    if(continuous_policy || !out || !state.mem_length || length!=state.mem_length) return state.error=ESP_ERR_INVALID_ARG;
    if(state.busy || !configured()) return state.error=ESP_ERR_INVALID_STATE;
    // Retain the maximum allocation/unit, but mount only this response's
    // aligned span. A short EOF must not leave a second unused DMA node live.
    // Validate before rounding so invalid lengths cannot overflow the addition.
    if(length>state.payload_capacity || length>mem_capture_max)return state.error=ESP_ERR_INVALID_SIZE;
    const std::size_t capacity=((length+dma_alignment-1)/dma_alignment)*dma_alignment;
    if(capacity>state.payload_capacity)return state.error=ESP_ERR_INVALID_SIZE;
    mem_trace_begin(length,capacity);
    const auto started=esp_timer_get_time();
    ++phases.read_count;
    phase.completed_verified=false;phase.completed_i=-1;phase.completed_o=-1;
    state.busy=true;state.received=false;state.event_valid=false;state.received_bytes=0;
    state.spin_done.store(false,std::memory_order_release);
    state.debug_ready=-1;state.debug_clock=-1;state.debug_rx_done=false;
    state.snapshot_size=0;state.snapshot_result=ESP_OK;
    const auto deadline=started+timeout_us;
    state.debug_flush_us=0;state.debug_flush_clocks=0;state.debug_core_reset=false;state.debug_apb_reset=false;
    state.debug_write_bits_before=0;state.debug_write_bits_after=0;state.debug_read_bits_before=0;state.debug_read_bits_after=0;
    state.debug_flush_ready_before=-1;state.debug_flush_ready_after=-1;state.debug_flush_clock_before=-1;state.debug_flush_clock_after=-1;
    esp_err_t result=ESP_OK;
    {state.debug_stage="flush_full_apb_core_and_fifo";PhaseTimer timing(phases.flush_us);result=flush_fifo_running_clock();}
    if(result==ESP_OK) {
        PhaseTimer timing(phases.cache_copy_us);
        result=mem_prepare_capture_payload(capacity);
    }
    state.expected_delimiter=state.tile_delimiter;
    if(result==ESP_OK) {PhaseTimer timing(phases.prepare_us);state.debug_stage="prepare_master_clock";result=prepare_clock();}
    if(result==ESP_OK) {
        PhaseTimer timing(phases.enable_us);state.debug_stage="rx_enable";add(dma_activity::ENABLE_CALLS);
        result=parlio_rx_unit_enable(state.rx,true);if(result==ESP_OK) state.rx_enabled=true;
    }
    if(result==ESP_OK) {PhaseTimer timing(phases.soft_start_us);state.debug_stage="start_delimiter";result=parlio_rx_soft_delimiter_start_stop(state.rx,state.expected_delimiter,true);}
    if(result==ESP_OK) {
        parlio_receive_config_t receive{};receive.delimiter=state.expected_delimiter;
        PhaseTimer timing(phases.receive_us);state.debug_stage="rx_receive";
        result=parlio_rx_unit_receive(state.rx,state.payload,capacity,&receive);
        mem_trace_record(MemTraceStage::AfterReceiveCall);
        phase.receive_i=PARL_IO.rx_clk_cfg.rx_clk_i_inv;phase.receive_o=PARL_IO.rx_clk_cfg.rx_clk_o_inv;
        phase.receive_verified=parlio_rx_unit_dock_phase_verified(state.rx) && parlio_dock_phase_matches(phase.positive,phase.receive_i,phase.receive_o);
        if(result==ESP_OK && !phase.receive_verified)result=ESP_ERR_INVALID_STATE;
    }
    if(result==ESP_OK) {
        PhaseTimer timing(phases.wait_us);state.debug_stage="rx_wait";
        const int remaining=remaining_ms(deadline);
        result=remaining?parlio_rx_unit_wait_all_done(state.rx,remaining):ESP_ERR_TIMEOUT;
        state.debug_rx_done=result==ESP_OK;
    }
    if(result==ESP_OK && !completed_sample_phase()){result=ESP_ERR_INVALID_STATE;state.debug_stage="sample_edge_changed_on_completion";}
    if(result==ESP_OK && (!state.received || !state.event_valid || state.received_bytes!=length)){state.debug_stage="validate_count";result=ESP_ERR_INVALID_SIZE;}
    state.debug_ready=gpio_get_level(GPIO_NUM_45);state.debug_clock=gpio_get_level(clock_pin);
    esp_err_t stopped;
    {PhaseTimer timing(phases.stop_us);stopped=stop_transfer(true);}
    mem_trace_record(MemTraceStage::Stopped);
    if(result==ESP_OK && stopped!=ESP_OK) {state.debug_stage="stop_transfer";result=stopped;}
    if(!state.rx_enabled && state.payload) {
        PhaseTimer timing(phases.cache_copy_us);
        state.snapshot_result=module_cache_sync(state.payload,capacity,ESP_CACHE_MSYNC_FLAG_DIR_M2C);
        if(state.snapshot_result==ESP_OK){std::memcpy(out,state.payload,length);add(dma_activity::COPY_BYTES,length);if(result==ESP_OK)state.debug_stage="complete";}
        else if(result==ESP_OK){state.debug_stage="snapshot_sync";result=state.snapshot_result;}
    }
    if(received)*received=state.received?std::size_t(state.received_bytes):0;
    state.debug_received_bytes=state.received_bytes;
    state.elapsed_us=esp_timer_get_time()-started;state.error=result;state.busy=false;
    if(mem_retain && result!=ESP_OK)mem_fault=true;
    return result;
}
// Deletes the one-shot context. Unlike shutdown() the pads are NOT reconfigured: a completed or failed read already
// left CLK as a GPIO output LOW, and the caller owns DIR/CLK until it disarms.
void mem_capture_end() {
    if(state.busy){mem_fault=true;return;}
    auto result=stop_transfer(false);
    if(result==ESP_OK && mem_retain && state.rx && state.payload){
        if(!parlio_rx_unit_dock_idle(state.rx))result=ESP_ERR_INVALID_STATE;
        else {state.mem_length=0;state.expected_delimiter=nullptr;return;}
    } else if(result==ESP_OK)result=release_context();
    if(result!=ESP_OK){state.error=result;mem_fault=true;}
}
esp_err_t read(std::uint8_t *out,std::size_t length) {
    if(continuous_policy) return state.error=ESP_ERR_INVALID_STATE;
    if(!out || (length!=24 && length!=90 && length!=2074)) return state.error=ESP_ERR_INVALID_ARG;
    if(state.busy || !configured()) return state.error=ESP_ERR_INVALID_STATE;
    const std::size_t capacity=length>128?dma_size:128;
    const auto started=esp_timer_get_time();
    ++phases.read_count;
    phase.completed_verified=false;phase.completed_i=-1;phase.completed_o=-1;
    state.busy=true;state.received=false;state.event_valid=false;state.received_bytes=0;
    state.spin_done.store(false,std::memory_order_release);
    state.debug_ready=-1;state.debug_clock=-1;state.debug_rx_done=false;
    state.snapshot_size=0;state.snapshot_result=ESP_OK;
    const auto deadline=started+timeout_us;
    // Flush stale FIFO bytes using internal clocks while physical CLK is
    // unmapped/steady HIGH. The wire prefix absorbs actual-capture startup.
    state.debug_flush_us=0;state.debug_flush_clocks=0;
    state.debug_core_reset=false;state.debug_apb_reset=false;
    state.debug_write_bits_before=0;state.debug_write_bits_after=0;
    state.debug_read_bits_before=0;state.debug_read_bits_after=0;
    state.debug_flush_ready_before=-1;state.debug_flush_ready_after=-1;
    state.debug_flush_clock_before=-1;state.debug_flush_clock_after=-1;
    state.debug_stage="persistent_context";
    esp_err_t result=ESP_OK;
    {
        state.debug_stage="flush_full_apb_core_and_fifo";
        PhaseTimer timing(phases.flush_us);
        result=flush_fifo_running_clock();
    }
    state.debug_warm_done=false;state.debug_warm_bytes=0;state.debug_warm_us=0;
    if(result==ESP_OK) {
        PhaseTimer timing(phases.cache_copy_us);
        std::memset(state.payload,0,capacity);add(dma_activity::PAYLOAD_ZERO_BYTES,capacity);
        result=module_cache_sync(state.payload,capacity,ESP_CACHE_MSYNC_FLAG_DIR_C2M);
    }
    state.expected_delimiter=length==24?state.short_delimiter:(length==90?state.row_delimiter:state.tile_delimiter);
    if(result==ESP_OK) {
        PhaseTimer timing(phases.prepare_us);
        state.debug_stage="prepare_master_clock";
        result=prepare_clock();
    }
    if(result==ESP_OK) {
        PhaseTimer timing(phases.enable_us);
        state.debug_stage="rx_enable";
        add(dma_activity::ENABLE_CALLS);
        result=parlio_rx_unit_enable(state.rx,true);
        if(result==ESP_OK) state.rx_enabled=true;
    }
    if(result==ESP_OK) {
        // Official IDF5.5.2 soft-delimiter test starts software validation
        // BEFORE receive. With an internal free-running clock, receive()
        // mounts DMA/config first and only then starts the sample clock.
        PhaseTimer timing(phases.soft_start_us);
        state.debug_stage="start_delimiter";
        result=parlio_rx_soft_delimiter_start_stop(state.rx,state.expected_delimiter,true);
    }
    if(result==ESP_OK) {
        parlio_receive_config_t receive{};receive.delimiter=state.expected_delimiter;
        PhaseTimer timing(phases.receive_us);
        state.debug_stage="rx_receive";
        result=parlio_rx_unit_receive(state.rx,state.payload,capacity,&receive);
        phase.receive_i=PARL_IO.rx_clk_cfg.rx_clk_i_inv;phase.receive_o=PARL_IO.rx_clk_cfg.rx_clk_o_inv;
        phase.receive_verified=parlio_rx_unit_dock_phase_verified(state.rx) && parlio_dock_phase_matches(phase.positive,phase.receive_i,phase.receive_o);
        if(result==ESP_OK && !phase.receive_verified)result=ESP_ERR_INVALID_STATE;
    }
    if(result==ESP_OK) {
        PhaseTimer timing(phases.wait_us);
        state.debug_stage="rx_wait";
        if(opt.spin_budget_us) spin_for_completion();
        const int remaining=remaining_ms(deadline);
        result=remaining?parlio_rx_unit_wait_all_done(state.rx,remaining):ESP_ERR_TIMEOUT;
        state.debug_rx_done=result==ESP_OK;
    }
    if(result==ESP_OK && !completed_sample_phase()){result=ESP_ERR_INVALID_STATE;state.debug_stage="sample_edge_changed_on_completion";}
    if(result==ESP_OK && (!state.received || !state.event_valid || state.received_bytes!=length)) {
        state.debug_stage="validate_count";result=ESP_ERR_INVALID_SIZE;
    }
    state.debug_ready=gpio_get_level(GPIO_NUM_45);state.debug_clock=gpio_get_level(clock_pin);
    esp_err_t stopped;
    {
        PhaseTimer timing(phases.stop_us);
        stopped=stop_transfer(true);
    }
    if(result==ESP_OK && stopped!=ESP_OK) {state.debug_stage="stop_transfer";result=stopped;}
    // A successful paused transfer has synchronized EOF and stopped clocks;
    // failures require public disable before touching stopped DMA memory.
    if(!state.rx_enabled && state.payload) {
        PhaseTimer timing(phases.cache_copy_us);
        state.snapshot_result=module_cache_sync(state.payload,capacity,ESP_CACHE_MSYNC_FLAG_DIR_M2C);
        if(state.snapshot_result==ESP_OK) {
            if(dma_optimize::keep_snapshot(result==ESP_OK,opt)) {std::memcpy(state.snapshot,state.payload,capacity);add(dma_activity::COPY_BYTES,capacity);state.snapshot_size=capacity;}
            else add(dma_activity::SNAPSHOT_SKIPPED_BYTES,capacity);
        }
    }
    if(result==ESP_OK) {PhaseTimer timing(phases.cache_copy_us);std::memcpy(out,state.payload,length);add(dma_activity::COPY_BYTES,length);state.debug_stage="complete";}
    // Retain allocations but reset hardware and enable/disable each response.
    // This is the physically validated cached-context baseline.
    state.debug_received_bytes=state.received_bytes;
    state.debug_recreated=false;state.recreate_us=0;
    state.elapsed_us=esp_timer_get_time()-started;state.error=result;state.busy=false;
    return result;
}

esp_err_t select_continuous(bool selected) {
    if(state.busy || state.rx || state.rx_enabled) return ESP_ERR_INVALID_STATE;
    continuous_policy=selected;return ESP_OK;
}
bool continuous() {return continuous_policy;}
bool last_body_crc_verified() {return body_crc_verified;}
std::int64_t stream_codec_us() {return stream.codec_us;}
StreamStats stream_stats() {
    StreamStats result;
    portENTER_CRITICAL(&activity_lock);
    const auto read=stream.queue.read.load(std::memory_order_acquire),write=stream.queue.write.load(std::memory_order_acquire),copied=stream.copied.load(std::memory_order_acquire);
    result.write_cursor32=write;result.read_cursor32=read;result.origin=stream.session_origin;result.session_id=stream.session_id;
    result.published_bytes=dma_stream::absolute_position(stream.snapshot_read_absolute,stream.snapshot_read_local,write)-stream.session_origin;
    result.consumed_bytes=dma_stream::absolute_position(stream.snapshot_read_absolute,stream.snapshot_read_local,read)-stream.session_origin;
    stream.copied_total=parlio_dock_extend_counter(stream.copied_total,stream.copied_previous,copied);stream.copied_previous=copied;result.isr_copy_bytes=stream.copied_total;
    result.last_match_end=stream.last_end_absolute;result.last_window_base=stream.last_window_absolute;
    result.descriptor_allocated=last_layout.allocated;result.descriptor_count=last_layout.node_count;result.descriptor_mounted=last_layout.mounted;result.descriptor_linked=last_layout.linked;result.descriptor_contiguous=last_layout.contiguous;
    std::memcpy(result.descriptor_sizes,last_layout.sizes,sizeof(result.descriptor_sizes));std::memcpy(result.descriptor_buffers,last_layout.buffers,sizeof(result.descriptor_buffers));std::memcpy(result.descriptor_next,last_layout.next,sizeof(result.descriptor_next));
    result.clock_source_selector=clock_snapshot.clock_source_selector;result.clock_divider=clock_snapshot.clock_divider;result.clock_numerator=clock_snapshot.clock_numerator;result.clock_denominator=clock_snapshot.clock_denominator;result.clock_actual_hz=clock_snapshot.clock_actual_hz;result.clock_verified=clock_snapshot.clock_verified;
    portEXIT_CRITICAL(&activity_lock);
    result.partial_callbacks=stream.partial.load();result.eof_callbacks=stream.eof.load();
    result.stash_overruns=stream.overruns.load();result.order_errors=stream.order.load();result.lost_bytes=stream.lost.load();
    result.fifo_overflows=stream.fifo.load();result.timeouts=stream.timeouts.load();result.packets=stream.packets.load();
    result.last_window_bytes=stream.last_window.load();result.last_match_offset=stream.last_offset.load();
    result.capture_stops=stream.capture_stops.load();result.ready_tail_stops=stream.ready_stops.load();result.budget_stops=stream.budget_stops.load();result.late_callback_bytes=stream.late_bytes.load();
    result.last_stop_reason=stream.stop_reason.load();result.last_stop_offset=stream.stop_offset.load();result.last_ready_latch_offset=stream.ready_latch.load();result.last_ready_latch_valid=stream.ready_seen.load();
    result.parser_result=int(stream.parser_result.load());result.started=stream.started.load();return result;
}
dma_stream::TimingStats stream_timing() {
    dma_stream::TimingStats result;
    for(unsigned i=0;i<dma_stream::TIMING_COUNT;i++) result.value[i]=stream.timing[i].load();
    result.failure_captured=stream.failure_captured.load(std::memory_order_acquire);
    if(result.failure_captured) {
        static_assert(sizeof(stream.loss_hardware)==sizeof(result.hardware));
        portENTER_CRITICAL(&activity_lock);result.head_bytes=stream.loss_head_bytes;result.tail_bytes=stream.loss_tail_bytes;std::memcpy(result.head,stream.loss_head,sizeof(result.head));std::memcpy(result.tail,stream.loss_tail,sizeof(result.tail));
        std::memcpy(result.history,stream.loss_history,sizeof(result.history));std::memcpy(result.hardware,&stream.loss_hardware,sizeof(result.hardware));std::memcpy(result.stopped_hardware,&stream.stopped_hardware,sizeof(result.stopped_hardware));portEXIT_CRITICAL(&activity_lock);
    }
    return result;
}
void set_header_close(bool on){header_close.store(on);}
bool get_header_close(){return header_close.load();}
static std::atomic<bool> early_end{true};static std::atomic<std::uint32_t> early_ends{0},early_misses{0};
void set_early_end(bool on) {early_end=on;}
EarlyEnds early_end_counts() {return {early_ends.load(),early_misses.load()};}
// READY fell, so a compact reply is complete, and a few us later all of it lies in the ring. The clock
// stops at once and the reply is read where it lies: no finished block is waited for, handed over or
// copied first. Only a right CRC counts: otherwise the clock runs again and the blocks are read one
// by one as before. from: the first byte that may belong to this reply.
static bool read_in_place(StripSink &sink,const std::uint8_t q[8],std::uint64_t absolute,std::uint32_t local,std::uint64_t from) {
    constexpr std::uint32_t line=64,ring=dma_stream::ring_bytes,longest=ring-4*dma_stream::block_bytes;
    std::uint32_t at=from>absolute && from-absolute<longest?std::uint32_t(from-absolute):0,synced=at&~(line-1);
    const auto *const bytes=stream.queue.bytes;
    // In a critical section the sync does not wait for the PPA driver on the other core (strip_dma.hpp).
    const auto have=[&](std::uint32_t end) {
        while(synced<end) {
            if(synced>=longest)return false;
            const auto offset=(local+synced)%ring,n=std::min<std::uint32_t>(1024,ring-offset);
            portENTER_CRITICAL(&start_lease_lock);const auto result=esp_cache_msync(stream.queue.bytes+offset,n,ESP_CACHE_MSYNC_FLAG_DIR_M2C);portEXIT_CRITICAL(&start_lease_lock);
            if(result!=ESP_OK)return false;
            synced+=n;
        }
        return true;
    };
    const auto byte=[&](std::uint32_t i) {return bytes[(local+i)%ring];};
    // The reply begins soon after the clock does: idle bytes and at most the rest of the reply before.
    for(const auto last=at+2*dma_stream::block_bytes;;++at) {
        if(at==last || !have(at+8))return false;
        if(byte(at)!=0x5a || byte(at+2)!=q[2] || byte(at+3)!=2)continue;
        std::uint8_t r[8];for(unsigned i=0;i<8;++i)r[i]=byte(at+i);
        if(link_crc16(r,6)!=(r[6]|std::uint16_t(r[7])<<8))continue;
        if(r[1])return false; // refused: the ordinary way reports it
        sink.begin(r);sink.matched=absolute+at;if(sink.units)*sink.units=std::uint16_t(r[4]|r[5]<<8);
        break;
    }
    for(at+=8;!sink.scanner->finished();) {
        if(!have(at+1))return false;
        const auto offset=(local+at)%ring,n=std::min(synced-at,ring-offset);
        sink.take(bytes+offset,n);at+=n;
    }
    return sink.found=sink.scanner->verified();
}
esp_err_t read_stream(std::uint8_t *out,std::size_t body_length,const std::uint8_t q[8]) {
    if(!continuous_policy || (!dma_stream::continuous_rate(state.frequency)) || (!out && !view_request && !strip_sink) || !q || body_length!=2058 || state.busy || !configured()) return state.error=ESP_ERR_INVALID_STATE;
    if(!stream_data_ready) {state.debug_stage="stream_event_not_initialized";return state.error=ESP_ERR_INVALID_STATE;}
    const auto started=esp_timer_get_time();const auto deadline=started+timeout_us;
    if(PARL_IO.rx_mode_cfg.rx_sw_en || GPIO.func_out_sel_cfg[clock_pin].out_sel!=SIG_GPIO_OUT_IDX) {state.debug_stage="stream_boundary_not_idle";return state.error=ESP_ERR_INVALID_STATE;}
    phase.completed_verified=false;phase.completed_i=-1;phase.completed_o=-1;
    state.busy=true;++phases.read_count;stream.codec_us=0;state.snapshot_size=0;state.debug_rx_done=false;
    view_body=nullptr;view_length=0;body_crc_verified=false;
    state.debug_flush_us=0;state.debug_flush_clocks=0;state.debug_core_reset=false;state.debug_apb_reset=false;
    state.expected_delimiter=state.ring_delimiter;state.debug_stage="stream_begin";
    const auto begin_read=stream.queue.read.load(std::memory_order_acquire);
    // Only already published old bytes are excluded. Keep the hardware's
    // unfinished descriptor intact; its later callback is parsed normally.
    const auto discarded=stream.queue.discard_published();
    std::uint64_t discarded_begin=0;
    if(!stream.consumer.advance(begin_read,discarded,discarded_begin)){state.busy=false;state.debug_stage="stream_cursor_discard_gap";return state.error=ESP_ERR_INVALID_STATE;}
    publish_cursor_snapshot();const auto absolute_begin=stream.consumer.absolute;const auto local_begin=stream.consumer.local;
    body_end_known.store(false,std::memory_order_release);std::size_t header_scan=0;
    strip_budget.store(strip_sink?std::uint32_t(strip_sink->length+strip_sink->length/50+8192):0,std::memory_order_release);
    const auto begin_write=stream.queue.read.load(std::memory_order_acquire);
    link_stream parser;const auto fence=std::max<std::uint64_t>(stream.fence,absolute_begin);
    auto parsed=link_stream_begin(&parser,q,body_length,fence,sizeof(stream.window),stream.window,sizeof(stream.window));
    // The tile parser knows no strip opcode; the sink validates this reply by itself.
    if(strip_sink) {parser.window=stream.window;parsed=LINK_STREAM_NEED_MORE;}
    stream.parser_result.store(parsed);stream.last_window.store(0);stream.last_offset.store(0);
    stream.timing[dma_stream::BEGIN_WRITE].store(begin_write);stream.timing[dma_stream::BEGIN_READ].store(begin_read);
    stream.timing[dma_stream::BEGIN_FENCE].store(fence);stream.timing[dma_stream::BEGIN_BACKLOG].store(begin_write-begin_read);
    for(unsigned i=dma_stream::CANDIDATE_US32;i<dma_stream::TIMING_COUNT;i++) stream.timing[i].store(0);
    stream.timing[dma_stream::FIRST_HEADER_INDEX].store(UINT32_MAX);stream.timing[dma_stream::FIRST_HEADER_PREFIX_INDEX].store(UINT32_MAX);
    stream.timing[dma_stream::DISCARDED_PUBLISHED_BYTES].store(discarded);
    stream.epoch_start.store(begin_write);stream.ready_latch.store(0);stream.ready_seen.store(false);stream.capture_closed.store(false);stream.crc_candidate.store(false,std::memory_order_release);stream.stop_reason.store(0);stream.stop_offset.store(0);
    (void)xSemaphoreTake(stream_data_ready,0); // Binary stale token, never a drain spin.
    esp_err_t result=parsed==LINK_STREAM_NEED_MORE?ESP_OK:ESP_ERR_INVALID_ARG;
    if(result==ESP_OK && !stream.started.load()) {
        {PhaseTimer timing(phases.flush_us);result=flush_fifo_running_clock();}
        if(result==ESP_OK) {PhaseTimer timing(phases.prepare_us);result=prepare_clock();}
        if(result==ESP_OK) {PhaseTimer timing(phases.enable_us);add(dma_activity::ENABLE_CALLS);result=parlio_rx_unit_enable(state.rx,true);if(result==ESP_OK) state.rx_enabled=true;}
        if(result==ESP_OK) {PhaseTimer timing(phases.soft_start_us);begin_active_window();stream.timing[dma_stream::SOFT_ON_BEGIN_US32].store(time32());result=parlio_rx_soft_delimiter_start_stop(state.rx,state.ring_delimiter,true);stream.timing[dma_stream::SOFT_ON_END_US32].store(time32());}
        if(result==ESP_OK) {PhaseTimer timing(phases.receive_us);parlio_receive_config_t receive{};receive.delimiter=state.ring_delimiter;receive.flags.partial_rx_en=true;receive.flags.indirect_mount=false;result=parlio_rx_unit_receive(state.rx,state.payload,dma_stream::ring_bytes,&receive);}
        if(result==ESP_OK && !capture_layout_clock()){result=ESP_ERR_INVALID_STATE;state.debug_stage="stream_layout_clock_readback_failed";}
        if(result==ESP_OK) stream.started.store(true);
    } else if(result==ESP_OK) {
        // Internal clock/DMA continue unmapped. Enable validation before mapping;
        // actual stale leading samples remain in the bounded observed stream.
        if(dma_stream::scaled && !capture_layout_clock(false)){result=ESP_ERR_INVALID_STATE;state.debug_stage="stream_layout_clock_readback_failed";}
        if(result==ESP_OK){PhaseTimer timing(phases.prepare_us);result=prepare_clock(false);}
        if(result==ESP_OK) {
            PhaseTimer timing(phases.soft_start_us);
            portENTER_CRITICAL(&start_lease_lock);
            const auto critical_begin=time32();
            begin_active_window();
            stream.timing[dma_stream::SOFT_ON_BEGIN_US32].store(time32());
            parlio_ll_rx_start_soft_recv(&PARL_IO,true);
            stream.timing[dma_stream::SOFT_ON_END_US32].store(time32());
            connect_clock_output();
            const auto critical_elapsed=time32()-critical_begin;
            portEXIT_CRITICAL(&start_lease_lock);
            atomic_max(stream.timing[dma_stream::SW_ON_MUX_CRITICAL_MAX_US],critical_elapsed);
        }
    }
    if(result==ESP_OK) {
        PhaseTimer timing(phases.wait_us);state.debug_stage="stream_wait";
        std::uint8_t block[dma_stream::block_bytes];
        struct Polling {
            bool on;
            explicit Polling(bool wanted):on(wanted && parlio_rx_dock_set_polling(state.rx,true)) {stream_polling=on;}
            ~Polling() {if(on) {stream_polling=false;parlio_rx_dock_set_polling(state.rx,false);}}
        } polling(strip_sink!=nullptr);
        // A compact reply is short on the wire but long to write out, and its length is not known
        // before. The clock keeps running meanwhile, so the idle bytes after the reply could fill
        // the stash. READY falls after the last byte: three more blocks and all of it is here.
        bool ready_fell=false,fell_found=false;std::uint32_t fell_at=0;
        const auto service=[&] {
            if(!polling.on)return;
            {link_steps::Clocks clocks(link_steps::totals.poll_clocks);const auto was=stream.queue.write.load(std::memory_order_relaxed);if(parlio_rx_dock_poll(state.rx)) {++link_steps::totals.polls;link_steps::totals.blocks+=(stream.queue.write.load(std::memory_order_relaxed)-was)/dma_stream::block_bytes;}}
            if(!strip_sink->compact() || stream.capture_closed.load(std::memory_order_relaxed))return;
            const auto written=stream.queue.write.load(std::memory_order_relaxed);
            if(!ready_fell && gpio_ll_get_level(&GPIO,GPIO_NUM_45)==0) {ready_fell=true;fell_found=strip_sink->found;fell_at=written;}
            if(!(strip_sink->found && strip_sink->complete()) && !(ready_fell && std::uint32_t(written-fell_at)>=3*dma_stream::block_bytes))return;
            // While this task polls, no callback runs elsewhere.
            parlio_ll_rx_start_soft_recv(&PARL_IO,false);
            stream.window_active.store(false,std::memory_order_release);stream.stop_reason.store(4u,std::memory_order_relaxed);
            stream.capture_stops.fetch_add(1,std::memory_order_relaxed);stream.capture_closed.store(true,std::memory_order_release);
            link_moves_bytes(false); // what is left happens in internal memory
        };
        // The ring holds the longest compact reply (41 KB) and the idle bytes that come while this
        // task wakes up: until READY falls the DMA needs nobody.
        link_steps::mark(link_steps::RxSetup);
        if(polling.on && strip_sink->compact()) {ready_sleep::wait(0,deadline);link_steps::until(link_steps::Reply,link_steps::interrupted.load());link_steps::mark(link_steps::ReplyWake);}
        if(polling.on && strip_sink->scanner && early_end.load(std::memory_order_relaxed) && gpio_ll_get_level(&GPIO,GPIO_NUM_45)==0) {
            const auto begun=esp_timer_get_time();
            while(esp_timer_get_time()-begun<5) {} // 128 more bytes push the last ones out of the FIFOs
            parlio_ll_rx_start_soft_recv(&PARL_IO,false);link_moves_bytes(false);
            const bool all=read_in_place(*strip_sink,q,stream.consumer.absolute,stream.consumer.local,stream.fence);
            (all?early_ends:early_misses).fetch_add(1,std::memory_order_relaxed);
            if(all) {
                stream.window_active.store(false,std::memory_order_release);stream.stop_reason.store(4u,std::memory_order_relaxed);
                stream.capture_stops.fetch_add(1,std::memory_order_relaxed);stream.capture_closed.store(true,std::memory_order_release);
                // The finished blocks hold nothing new.
                (void)parlio_rx_dock_poll(state.rx);const auto from=stream.queue.read.load(std::memory_order_relaxed);std::uint64_t skipped=0;
                if(!stream.consumer.advance(from,stream.queue.discard_published(),skipped)) {result=ESP_ERR_INVALID_RESPONSE;state.debug_stage="stream_cursor_discard_gap";}
            } else {strip_sink->found=false;link_moves_bytes(true);parlio_ll_rx_start_soft_recv(&PARL_IO,true);}
            stream.codec_us+=esp_timer_get_time()-begun;
        }
        while(result==ESP_OK && esp_timer_get_time()<deadline) {
            service();
            if(strip_sink && strip_sink->compact() && strip_sink->found && stream.capture_closed.load(std::memory_order_relaxed) &&
               !strip_sink->complete() && stream.queue.read.load(std::memory_order_relaxed)==stream.queue.write.load(std::memory_order_acquire))
                {strip_sink->abandoned=true; // READY fell and every byte was seen, but the tokens do not end.
                std::snprintf(compact_note,sizeof(compact_note),"left %u len %u fell %u closed %u start %u hdr %u bad %d reason %u fellhdr %d",strip_sink->missing(),unsigned(strip_sink->body()),unsigned(fell_at-stream.epoch_start.load()),unsigned(stream.queue.write.load()-stream.epoch_start.load()),unsigned(stream.epoch_start.load()%2048),unsigned(strip_sink->matched-absolute_begin),int(strip_sink->failed()),unsigned(stream.stop_reason.load()),int(fell_found));}
            if(stream.fatal.load(std::memory_order_acquire)) {result=ESP_ERR_INVALID_RESPONSE;state.debug_stage="stream_stash_loss";break;}
            if(PARL_IO.int_raw.val&PARLIO_LL_EVENT_RX_FIFO_FULL) {stream.fifo.fetch_add(1);result=ESP_ERR_INVALID_RESPONSE;state.debug_stage="stream_fifo_overflow";break;}
            std::uint32_t offset=0;
            if(strip_sink && strip_sink->found) {
                // Straight from the stash to the picture. The block is the ISR's again
                // only after its bytes were copied and summed.
                if(const auto *ready_block=stream.queue.front(offset)) {
                    std::uint64_t at=0;const auto sink_begin=esp_timer_get_time();
                    if(!stream.consumer.advance(offset,sizeof(block),at)) {result=ESP_ERR_INVALID_RESPONSE;state.debug_stage="stream_cursor_pop_gap";break;}
                    if(strip_sink->compact()) {
                        const auto step=strip_sink->step();
                        for(std::size_t i=0;i<sizeof(block) && !strip_sink->complete();i+=step) {strip_sink->take(ready_block+i,step);service();}
                    } else strip_sink->take(ready_block,sizeof(block));
                    stream.queue.release();
                    add(dma_activity::COPY_BYTES,sizeof(block));stream.codec_us+=esp_timer_get_time()-sink_begin;
                    continue;
                }
            }
            // Once the header is found only front() may take blocks: a block that arrives between
            // the two calls must not reach the header search again.
            if((strip_sink && strip_sink->found) || !stream.queue.pop(block,offset)) {
                if(strip_sink && strip_sink->complete() && stream.capture_closed.load(std::memory_order_acquire) && gpio_get_level(GPIO_NUM_45)==0 && !parlio_rx_dock_irq_pending(state.rx) && stream.queue.read.load(std::memory_order_acquire)==stream.queue.write.load(std::memory_order_acquire)) {
                    parsed=LINK_STREAM_UNIQUE; // Every byte arrived; read_strip judges the CRC.
                    break;
                }
                // Drain all currently published blocks and pending callback IRQs
                // after ISR closure. Unfinished descriptor bytes stay for next epoch.
                if(parsed==LINK_STREAM_CANDIDATE && stream.capture_closed.load(std::memory_order_acquire) && gpio_get_level(GPIO_NUM_45)==0 && !parlio_rx_dock_irq_pending(state.rx) && stream.queue.read.load(std::memory_order_acquire)==stream.queue.write.load(std::memory_order_acquire)) {
                    const auto final_begin=esp_timer_get_time();parsed=link_stream_finalize(&parser);stream.codec_us+=esp_timer_get_time()-final_begin;
                    stream.parser_result.store(parsed);result=parsed==LINK_STREAM_UNIQUE?ESP_OK:ESP_ERR_INVALID_RESPONSE;
                    if(result==ESP_OK && !dma_stream::body_within_lease(absolute_begin,parser.matched_end)) {result=ESP_ERR_INVALID_RESPONSE;state.debug_stage="stream_body_over_budget";}
                    else if(result!=ESP_OK) state.debug_stage="stream_closed_incomplete";
                    break;
                }
                // One-tick heartbeat also handles closed+IRQ-pending with no
                // future callback. Keep the same absolute deadline; wakeup may
                // add up to one requested tick plus scheduler/ISR latency.
                if(!polling.on)(void)xSemaphoreTake(stream_data_ready,1);
                continue;
            }
            std::uint64_t absolute_offset=0;
            if(!stream.consumer.advance(offset,sizeof(block),absolute_offset)){result=ESP_ERR_INVALID_RESPONSE;state.debug_stage="stream_cursor_pop_gap";break;}
            add(dma_activity::COPY_BYTES,sizeof(block));
            if(strip_sink) {
                auto &sink=*strip_sink;const auto sink_begin=esp_timer_get_time();
                {
                    if(sink.scanned+sizeof(block)>sizeof(stream.window)) {result=ESP_ERR_INVALID_RESPONSE;state.debug_stage="strip_header_missing";break;}
                    std::memcpy(stream.window+sink.scanned,block,sizeof(block));sink.scanned+=sizeof(block);parser.window_size=sink.scanned;
                    link_steps::Clocks clocks(link_steps::totals.search_clocks);
                    for(;header_scan+8<=sink.scanned;header_scan++) {
                        const auto *r=stream.window+header_scan;
                        if(r[0]!=0x5a || r[2]!=q[2] || r[3]!=2 || link_crc16(r,6)!=(r[6]|std::uint16_t(r[7])<<8))continue;
                        if(r[1]) {sink.refused=true;result=ESP_ERR_NOT_ALLOWED;state.debug_stage="strip_refused";break;}
                        sink.found=true;sink.matched=absolute_begin+header_scan;
                        if(sink.units)*sink.units=std::uint16_t(r[4]|r[5]<<8);
                        sink.begin(r);
                        if(!sink.compact()) {
                            body_end.store(local_begin+std::uint32_t(header_scan+8+sink.length+4),std::memory_order_relaxed);
                            body_end_known.store(true,std::memory_order_release);
                        }
                        for(std::size_t i=header_scan+8;i<sink.scanned;) {
                            const auto part=sink.compact()?std::min<std::size_t>(sink.step(),sink.scanned-i):sink.scanned-i;
                            sink.take(stream.window+i,part);i+=part;service();
                        }
                        break;
                    }
                }
                stream.codec_us+=esp_timer_get_time()-sink_begin;
                if(result!=ESP_OK)break;
                continue;
            }
            const auto codec_begin=esp_timer_get_time();stream.timing[dma_stream::LAST_FEED_BEGIN_US32].store(std::uint32_t(codec_begin));const auto before_window=parser.window_size;parsed=link_stream_feed(&parser,absolute_offset,block,sizeof(block));add(dma_activity::COPY_BYTES,parser.window_size-before_window);stream.codec_us+=esp_timer_get_time()-codec_begin;
            const auto feed_end=time32();stream.timing[dma_stream::LAST_FEED_END_US32].store(feed_end);
            if(header_close.load(std::memory_order_relaxed) && !body_end_known.load(std::memory_order_relaxed)) {
                for(;header_scan+8<=parser.window_size;header_scan++) {
                    if(stream.window[header_scan]!=0x5a || !link_validate_response(stream.window+header_scan,q))continue;
                    body_end.store(local_begin+std::uint32_t(parser.window_base+header_scan+body_length-absolute_begin),std::memory_order_relaxed);
                    body_end_known.store(true,std::memory_order_release);break;
                }
            }
            // This is only a provisional, fully CRC-checked body. It permits
            // bounded ISR closure, never acceptance; UNIQUE/fence/order checks
            // below still examine every subsequently published byte.
            stream.crc_candidate.store(parsed==LINK_STREAM_CANDIDATE && dma_stream::body_within_lease(absolute_begin,parser.matched_end),std::memory_order_release);
            if(parsed==LINK_STREAM_CANDIDATE && !stream.timing[dma_stream::CANDIDATE_US32].load()) {
                stream.timing[dma_stream::CANDIDATE_US32].store(feed_end);stream.timing[dma_stream::CANDIDATE_WRITE].store(stream.queue.write.load());stream.timing[dma_stream::CANDIDATE_READ].store(stream.queue.read.load());stream.timing[dma_stream::CANDIDATE_PARSE_US].store(feed_end-std::uint32_t(codec_begin));
            }
            stream.parser_result.store(parsed);
            if(link_stream_failed(parsed)) {result=ESP_ERR_INVALID_RESPONSE;state.debug_stage="stream_parser_error";break;}
        }
        if(result==ESP_OK && parsed!=LINK_STREAM_UNIQUE) {stream.timeouts.fetch_add(1);result=ESP_ERR_TIMEOUT;state.debug_stage="stream_timeout";}
    }
    link_steps::mark(link_steps::Tail);
    if(result!=ESP_OK) capture_stream_loss(&parser);
    {
        PhaseTimer timing(phases.stop_us);
        if(result==ESP_OK) {
            stream.timing[dma_stream::SOFT_OFF_BEGIN_US32].store(time32());
            result=parlio_rx_soft_delimiter_start_stop(state.rx,state.ring_delimiter,false);
            const auto off_end=time32();stream.timing[dma_stream::SOFT_OFF_END_US32].store(off_end);stream.window_active.store(false,std::memory_order_release);
            const auto off_write=stream.queue.write.load();stream.timing[dma_stream::SOFT_OFF_WRITE].store(off_write);stream.timing[dma_stream::SOFT_OFF_READ].store(stream.queue.read.load());
            if(stream.timing[dma_stream::CANDIDATE_US32].load()) {stream.timing[dma_stream::CANDIDATE_TO_SOFT_OFF_US].store(off_end-stream.timing[dma_stream::CANDIDATE_US32].load());stream.timing[dma_stream::CANDIDATE_TO_SOFT_OFF_BYTES].store(off_write-stream.timing[dma_stream::CANDIDATE_WRITE].load());}
            const auto low=clock_gpio_low();if(result==ESP_OK) result=low;
        } else stop_transfer(true);
        if(result!=ESP_OK && state.rx_enabled) stop_transfer(true);
    }
    // A callback can publish loss while the final observed block is parsed.
    // Close validation/clock output first, then recheck before accepting bytes.
    if(result==ESP_OK && stream.fatal.load(std::memory_order_acquire)) {result=ESP_ERR_INVALID_RESPONSE;state.debug_stage="stream_loss_on_close";}
    if(result==ESP_OK && (PARL_IO.int_raw.val&PARLIO_LL_EVENT_RX_FIFO_FULL)) {stream.fifo.fetch_add(1);result=ESP_ERR_INVALID_RESPONSE;state.debug_stage="stream_fifo_on_close";}
    if(result==ESP_OK && !completed_sample_phase()){result=ESP_ERR_INVALID_STATE;state.debug_stage="stream_sample_edge_changed_on_close";}
    if(result!=ESP_OK) capture_stream_loss(&parser);
    if(result!=ESP_OK && state.rx_enabled) stop_transfer(true);
    if(result!=ESP_OK && !state.rx_enabled && stream.failure_captured.load()) {
        parlio_rx_dock_snapshot_t stopped{};parlio_rx_dock_snapshot_stopped(state.rx,&stopped);
        portENTER_CRITICAL(&activity_lock);stream.stopped_hardware=stopped;portEXIT_CRITICAL(&activity_lock);
    }
    if(result!=ESP_OK) {
        unsigned headers=0;
        for(std::size_t i=0;i+4<=parser.window_size;i++) {
            const auto *r=stream.window+i;
            if(r[0]!=0x5a || r[1]!=0 || r[2]!=q[2] || r[3]!=2) continue;
            if(stream.timing[dma_stream::FIRST_HEADER_PREFIX_INDEX].load()==UINT32_MAX) {stream.timing[dma_stream::FIRST_HEADER_PREFIX_INDEX].store(i);stream.timing[dma_stream::HEADER_PREFIX_AVAILABLE].store(parser.window_size-i);}
            if(i+8<=parser.window_size && link_validate_response(r,q)) {
                if(!headers) {stream.timing[dma_stream::FIRST_HEADER_INDEX].store(i);stream.timing[dma_stream::HEADER_BODY_AVAILABLE].store(parser.window_size-i);}
                ++headers;
            }
        }
        stream.timing[dma_stream::HEADER_VALID_COUNT].store(headers);
    }
    state.debug_ready=gpio_get_level(GPIO_NUM_45);state.debug_clock=gpio_get_level(clock_pin);
    state.debug_received_bytes=parser.window_size;stream.last_window.store(parser.window_size);
    { PhaseTimer timing(phases.cache_copy_us);
    const auto snapshot=std::min(parser.window_size,sizeof(state.snapshot));
    const bool keep=dma_optimize::keep_snapshot(result==ESP_OK,opt);
    if(snapshot && keep) {std::memcpy(state.snapshot,stream.window,snapshot);add(dma_activity::COPY_BYTES,snapshot);}
    else if(snapshot) add(dma_activity::SNAPSHOT_SKIPPED_BYTES,snapshot);
    state.snapshot_size=keep?snapshot:0;state.snapshot_result=ESP_OK;
    if(result==ESP_OK && strip_sink) {
        const auto end=strip_sink->matched+8+strip_sink->body();
        stream.fence=end;portENTER_CRITICAL(&activity_lock);stream.last_end_absolute=end;portEXIT_CRITICAL(&activity_lock);
        stream.last_offset.store(std::uint32_t(strip_sink->matched-absolute_begin));
        stream.packets.fetch_add(1);state.debug_rx_done=true;state.debug_stage="strip_complete";
    } else if(result==ESP_OK) {
        const auto body=link_stream_body(&parser);
        if(!body) result=ESP_ERR_INVALID_RESPONSE;
        else {if(view_request) {view_body=body;view_length=body_length;add(dma_activity::ZERO_COPY_VIEW_BYTES,body_length);} else {std::memcpy(out,body,body_length);add(dma_activity::COPY_BYTES,body_length);}stream.fence=parser.matched_end;stream.last_offset.store(parser.matched_offset-parser.window_base);portENTER_CRITICAL(&activity_lock);stream.last_end_absolute=parser.matched_end;portEXIT_CRITICAL(&activity_lock);stream.packets.fetch_add(1);body_crc_verified=true;state.debug_rx_done=true;state.debug_stage="stream_complete";}
    }
    }
    portENTER_CRITICAL(&activity_lock);stream.last_window_absolute=parser.window_base;portEXIT_CRITICAL(&activity_lock);publish_cursor_snapshot();
    if(result!=ESP_OK){failed_window_valid.store(false,std::memory_order_release);failed_window_size=std::min(parser.window_size,sizeof(failed_window));if(failed_window_size){std::memcpy(failed_window,stream.window,failed_window_size);add(dma_activity::COPY_BYTES,failed_window_size);}std::memcpy(failed_request,q,8);failed_window_begin=parser.window_base;failed_window_valid.store(true,std::memory_order_release);}
    stream.crc_candidate.store(false,std::memory_order_release);
    state.elapsed_us=esp_timer_get_time()-started;state.error=result;state.busy=false;return result;
}

static std::atomic<bool> strip_dma_on{true},strip_dma_ahb{false};
static std::atomic<unsigned> receive_priority{5};
void set_receive_priority(unsigned priority) {receive_priority=priority;}
void link_moves_bytes(bool now) {for(auto *e:{&strip_engine,&second_engine}) {if(now)e->link_begin();else e->link_end();}}
void set_two_copies(bool on) {two_copies=on;}
void set_band_check(bool on) {strip_dma::band_check.on=on;}
BandChecks band_checks() {const auto &c=strip_dma::band_check;return {c.bands.load(),c.stale.load(),c.late.load(),c.healed.load(),c.stuck.load()};}
void give_back_bands() {
    auto *flag=engine_taken;
    for(auto *e:{&strip_engine,&second_engine}) {if(!flag->test_and_set(std::memory_order_acquire)) {e->give_back();flag->clear(std::memory_order_release);}++flag;}
}
void set_bus_turns(bool on) {strip_engine.turns_on=second_engine.turns_on=on;}
static CopyRest copy_rest;
static std::uint32_t now_ms() {return std::uint32_t(esp_timer_get_time()/1000);}
static struct {std::uint64_t rows,strips,dma_strips,refused,lost,take,crc,wait,start,sync;} strip_sums{}; // clocks; activity_lock
void set_strip_dma(bool on,bool ahb) {
    strip_dma_ahb=ahb;copy_rest.clear();strip_dma_on=on;
    portENTER_CRITICAL(&activity_lock);strip_sums={};portEXIT_CRITICAL(&activity_lock);
}
StripTimes strip_times() {
    portENTER_CRITICAL(&activity_lock);const auto s=strip_sums;portEXIT_CRITICAL(&activity_lock);
    const double us=esp_rom_get_cpu_ticks_per_us();StripTimes t;
    t.selected=strip_dma_on;t.ahb=strip_dma_ahb;t.internal_bytes=strip_engine.internal_bytes()+second_engine.internal_bytes();
    t.problem=copy_rest.failures()?copy_rest.problem():strip_engine.problem();t.faulted=copy_rest.rests();
    t.rows=s.rows;t.strips=s.strips;t.dma_strips=s.dma_strips;t.refused=s.refused;t.lost=s.lost;
    t.decode_us=double(s.take-s.crc-s.wait-s.start)/us;t.crc_us=double(s.crc)/us;
    t.wait_us=double(s.wait)/us;t.start_us=double(s.start)/us;t.sync_us=double(s.sync)/us;
    return t;
}
esp_err_t read_strip(std::uint8_t *out,std::size_t length,const std::uint8_t q[8],std::uint16_t *units,bool compact,std::size_t *body,std::uint8_t *raw,std::size_t raw_room,std::size_t *kept) {
    if(kept)*kept=0;
    if(!out || length<1280 || length>40960 || !header_close.load())return state.error=ESP_ERR_INVALID_ARG;
    // Before the copies of expand_strip(): a receiver that waits for them loses bytes.
    (void)parlio_rx_dock_set_priority(state.rx,receive_priority);
    crc32_fast::build();StripSink sink{out,length,units};strip_sink=&sink;
    static StripDecoder decoder;static StripScanner scanner;
    std::optional<StripBands> bands;std::uint32_t sync_cycles=0;crc_cycles=0;
    // Kept tokens are written later, by expand_strip().
    const bool wanted=strip_dma_on && !(compact && raw) && copy_rest.over(now_ms());
    if(compact && raw) {sink.scanner=&scanner;sink.raw=raw;sink.raw_room=raw_room;}
    else if(compact)sink.decoder=&decoder;
    if(wanted) {
        const auto begun=esp_cpu_get_cycle_count();
        if(strip_engine.prepare(out,length,strip_dma_ahb?strip_dma::Bus::Ahb:strip_dma::Bus::Axi)) {bands.emplace(strip_engine,length);sink.bands=&*bands;}
        sync_cycles=esp_cpu_get_cycle_count()-begun;
    }
    // With bands of its own read_strip copies while it receives, as before: only the other way takes turns.
    if(!bands)link_moves_bytes(true);
    auto result=read_stream(nullptr,2058,q);
    link_moves_bytes(false);link_steps::mark(link_steps::RxStop);
    strip_sink=nullptr;strip_budget.store(0,std::memory_order_release);
    std::uint32_t late_wait=0;bool lost=false;
    if(bands) {
        // Whatever happened to the transfer: no copy may outlive this call, and the CPU must
        // not keep lines that it loaded before the copies ended.
        const auto waited=bands->waited();
        bands->finish([]{});late_wait=bands->waited()-waited;
        const auto begun=esp_cpu_get_cycle_count();
        if(!strip_engine.settle(length))bands->fail();
        sync_cycles+=esp_cpu_get_cycle_count()-begun;
        lost=bands->lost();
        if(lost)copy_rest.failed(strip_engine.problem(),now_ms()); // the second read goes the CPU way
    }
    portENTER_CRITICAL(&activity_lock);
    auto &sums=strip_sums;sums.rows+=length/1280;++sums.strips;sums.dma_strips+=bands.has_value();sums.refused+=wanted && !bands;sums.lost+=lost;
    sums.take+=sink.take_cycles+late_wait;sums.crc+=crc_cycles;sums.sync+=sync_cycles;
    if(bands) {sums.wait+=bands->waited();sums.start+=bands->started();}
    portEXIT_CRITICAL(&activity_lock);
    if(!bands && !sink.scanner && result==ESP_OK)cpu_overlay::early.lay(reinterpret_cast<std::uint16_t *>(out),out,length);
    if(body)*body=sink.body();
    if(kept && sink.scanner)*kept=scanner.tokens();
    // The transfer ended normally and the link stays usable: the caller may read again.
    if(result==ESP_OK && !sink.verified())result=state.error=ESP_ERR_INVALID_CRC;
    return result;
}

bool expand_strip(const std::uint8_t *raw,std::size_t bytes,std::uint8_t *out,std::size_t length) {
    unsigned which=2;
    const auto begun=esp_cpu_get_cycle_count();
    if(strip_dma_on && copy_rest.over(now_ms()))
        for(unsigned i=0;i<(two_copies.load()?2u:1u);++i)if(!engine_taken[i].test_and_set(std::memory_order_acquire)) {which=i;break;}
    if(which<2) {
        auto &engine=which?second_engine:strip_engine;
        bool done=false,lost=false;std::uint32_t waited=0,started=0,sync=0;
        const auto bus=strip_dma_ahb?strip_dma::Bus::Ahb:strip_dma::Bus::Axi;
        const bool ready=engine.prepare(out,length,bus);
        if(ready) {
            sync=esp_cpu_get_cycle_count()-begun;
            StripBands bands(engine,length);static strip_rle::Decoder<strip_rle::no_crc> decoders[2];auto &decoder=decoders[which];static constexpr std::uint8_t header[6]{};
            decoder.begin(reinterpret_cast<std::uint16_t *>(bands.band()),std::uint32_t(length/2),header,std::uint32_t(bands.room()/2));
            bands.take(decoder,raw,bytes,[]{});bands.finish([]{});
            const auto settling=esp_cpu_get_cycle_count();
            if(!engine.settle(length))bands.fail();
            sync+=esp_cpu_get_cycle_count()-settling;
            lost=bands.lost();if(lost)copy_rest.failed(engine.problem(),now_ms());
            done=!lost && !decoder.failed() && !decoder.missing();waited=bands.waited();started=bands.started();
        }
        engine_taken[which].clear(std::memory_order_release);
        portENTER_CRITICAL(&activity_lock);
        auto &sums=strip_sums;sums.take+=esp_cpu_get_cycle_count()-begun-sync;sums.dma_strips+=ready;sums.refused+=!ready;sums.lost+=lost;sums.wait+=waited;sums.start+=started;sums.sync+=sync;
        portEXIT_CRITICAL(&activity_lock);
        if(done)return true;
    }
    const auto again=esp_cpu_get_cycle_count();
    const bool whole=strip_rle::expand(raw,bytes,reinterpret_cast<std::uint16_t *>(out),std::uint32_t(length/2));
    if(whole)cpu_overlay::early.lay(reinterpret_cast<std::uint16_t *>(out),out,length);
    portENTER_CRITICAL(&activity_lock);strip_sums.take+=esp_cpu_get_cycle_count()-again;portEXIT_CRITICAL(&activity_lock);
    return whole;
}

void shutdown() {
    if(state.busy){mem_fault=true;return;}
    mem_owned_payload_selected=false;
    mem_retain=false;mem_rx_only_reset=false;mem_full_apb_restore_tx=false;mem_compact_restore_guard=false;
    const auto stopped=stop_transfer(false);
    const auto released=stopped==ESP_OK?release_context():stopped;
    if(stopped!=ESP_OK) state.error=stopped;
    if(released!=ESP_OK) state.error=released;
    if(stopped==ESP_OK && released==ESP_OK)mem_fault=false;
    pins_input();
}
PhaseStats phase_stats() {return phases;}
dma_activity::Counts activity_stats() {
    dma_activity::Counts result;
    portENTER_CRITICAL(&activity_lock);result=activity;portEXIT_CRITICAL(&activity_lock);
    parlio_dock_counters_t driver{};parlio_rx_dock_get_counters(&driver);
    static_assert(dma_activity::TX_PAYLOAD_ALLOCATIONS-dma_activity::DRIVER_GDMA_RESET_CALLS==PARLIO_DOCK_COUNTER_COUNT);
    for(unsigned i=0;i<PARLIO_DOCK_COUNTER_COUNT;i++) result.value[dma_activity::DRIVER_GDMA_RESET_CALLS+i]=driver.value[i];
    return result;
}
std::uint32_t rounded_frequency_hz(std::uint32_t requested) {
    return clock_plan(requested).sdk_actual_hz;
}
dock_dma_clock::Plan clock_plan(std::uint32_t requested) {
    if(!dock_dma_clock::supported(requested))return {};
    if(state.clock.requested_hz==requested && state.clock.valid())return state.clock;
    const auto source=requested==500000?PARLIO_CLK_SRC_XTAL:PARLIO_CLK_SRC_PLL_F160M;std::uint32_t hz=0;
    if(esp_clk_tree_src_get_freq_hz(static_cast<soc_module_clk_t>(source),ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED,&hz)!=ESP_OK)return {};
    return dock_dma_clock::calculate(requested,hz);
}
dock_dma_clock::Plan mem_clock_readback() {
    auto p=state.clock;
    const auto selector=HP_SYS_CLKRST.peri_clk_ctrl117.reg_parlio_rx_clk_src_sel;
    p.source_hz=selector==0?40000000u:selector==2?160000000u:0u;
    p.integer=HP_SYS_CLKRST.peri_clk_ctrl117.reg_parlio_rx_clk_div_num+1;
    p.numerator=HP_SYS_CLKRST.peri_clk_ctrl118.reg_parlio_rx_clk_div_numerator;
    p.denominator=HP_SYS_CLKRST.peri_clk_ctrl118.reg_parlio_rx_clk_div_denominator;
    const bool matches=p.source_hz==state.clock.source_hz&&dock_dma_clock::same_divider(state.clock,p.integer,p.numerator,p.denominator);
    p.driver_verified=state.clock.driver_verified&&matches;p.restore_verified=state.clock.restore_verified&&matches;
    const uint64_t denominator=p.denominator?p.denominator:1;
    p.sdk_actual_hz=p.integer?uint32_t(uint64_t(p.source_hz)*denominator/(uint64_t(p.integer)*denominator+p.numerator)):0;
    return p;
}
bool set_sample_positive(bool requested){
    if(state.busy || mem_fault)return false;
    if(state.rx || state.payload)return mem_retain && !state.mem_length && !state.rx_enabled && requested==phase.positive && parlio_rx_unit_dock_idle(state.rx);
    phase={};phase.positive=requested;return true;
}
dock_rx_phase::State input_phase(){return phase;}
bool failed_stream_window_available(){return failed_window_valid.load(std::memory_order_acquire);}
std::size_t failed_stream_window_size(){return failed_window_size;}
std::size_t copy_failed_stream_window(std::uint8_t *out,std::size_t capacity,std::uint64_t *begin,std::uint8_t *request){
    if(!failed_window_valid.load(std::memory_order_acquire) || state.busy || state.rx_enabled || !out)return 0;
    const auto n=std::min(capacity,failed_window_size);if(n)std::memcpy(out,failed_window,n);if(begin)*begin=failed_window_begin;if(request)std::memcpy(request,failed_request,8);return n;
}
bool configured() {return state.rx && state.payload && state.frequency;}
bool mem_quiescent() {
    if(mem_fault)return false;
    if(mem_retain && state.rx && state.payload)return !state.busy&&!state.rx_enabled&&!state.mem_length&&
        !state.expected_delimiter&&!state.short_delimiter&&!state.row_delimiter&&!state.ring_delimiter&&
        state.tile_delimiter&&!continuous_policy&&!stream.started.load()&&!stream.window_active.load()&&parlio_rx_unit_dock_idle(state.rx);
    return !state.busy&&!state.rx_enabled&&!state.rx&&!state.payload&&!state.frequency&&
        !state.short_delimiter&&!state.row_delimiter&&!state.tile_delimiter&&!state.ring_delimiter&&!state.expected_delimiter&&
        !stream.started.load()&&!stream.window_active.load()&&!continuous_policy;
}
esp_err_t mem_trace_enable(bool enabled){
    if(state.busy||state.rx_enabled||state.rx||state.payload)return ESP_ERR_INVALID_STATE;
    mem_trace_selected=enabled;return ESP_OK;
}
bool mem_trace_snapshot(MemTrace &out){
    if(state.busy||state.rx_enabled)return false;
    const auto mask=mem_trace_mask.load(std::memory_order_acquire);
    out=mem_trace_data;out.valid_mask=mask;return out.enabled && mask;
}
// Select only while fully released, before mem_session_begin(). Selection
// never grants CPU write access to the retained DMA destination.
esp_err_t mem_select_owned_payload(bool enabled){
    if(mem_fault || mem_retain || state.busy || state.rx_enabled || state.rx || state.payload || state.frequency || state.mem_length ||
       state.short_delimiter || state.row_delimiter || state.tile_delimiter || state.ring_delimiter || state.expected_delimiter ||
       stream.started.load() || stream.window_active.load() || continuous_policy)return ESP_ERR_INVALID_STATE;
    mem_owned_payload_selected=enabled;return ESP_OK;
}
esp_err_t mem_session_begin(bool retain,bool rx_only_reset,bool full_apb_restore_tx,bool compact_restore_guard){
    if(compact_restore_guard&&!full_apb_restore_tx)return ESP_ERR_INVALID_ARG;
    if((rx_only_reset&&full_apb_restore_tx)||((rx_only_reset||full_apb_restore_tx)&&!retain))return ESP_ERR_INVALID_ARG;
    if(state.busy||state.rx_enabled||state.rx||state.payload||state.frequency||state.mem_length||
       state.short_delimiter||state.row_delimiter||state.tile_delimiter||state.ring_delimiter||state.expected_delimiter||
       stream.started.load()||stream.window_active.load()||continuous_policy)return ESP_ERR_INVALID_STATE;
    if(mem_trace_selected){mem_trace_data={};mem_trace_mask.store(0,std::memory_order_relaxed);}
    mem_retain=retain;mem_rx_only_reset=rx_only_reset;mem_full_apb_restore_tx=full_apb_restore_tx;mem_compact_restore_guard=compact_restore_guard;mem_fault=false;mem_reuses=0;return ESP_OK;
}
esp_err_t mem_session_end(){
    if(state.busy)return ESP_ERR_INVALID_STATE;
    mem_owned_payload_selected=false;
    mem_retain=false;mem_rx_only_reset=false;mem_full_apb_restore_tx=false;mem_compact_restore_guard=false;
    const auto stopped=stop_transfer(false);
    if(stopped!=ESP_OK){mem_fault=true;return state.error=stopped;}
    const auto released=release_context();
    if(released!=ESP_OK){mem_fault=true;return state.error=released;}
    mem_fault=false;return ESP_OK;
}
MemSessionStats mem_session_stats(){return {mem_retain,state.busy||state.rx_enabled||state.mem_length!=0,state.payload!=nullptr,state.rx!=nullptr,mem_fault,mem_reuses,mem_isr_callbacks.load(std::memory_order_relaxed),mem_rx_only_reset,mem_full_apb_restore_tx,mem_compact_restore_guard};}
esp_err_t last_error() {return state.error;}
std::int64_t last_elapsed_us() {return state.elapsed_us;}
std::uint32_t frequency_hz() {return state.frequency;}
std::size_t last_received_bytes() {return state.debug_received_bytes;}
std::size_t copy_last_received(std::uint8_t *out,std::size_t capacity) {
    if(!out || state.busy || state.rx_enabled || !state.payload) return 0;
    std::size_t count=state.received_bytes;if(count>dma_size)count=dma_size;if(count>capacity)count=capacity;
    if(count) {std::memcpy(out,state.payload,count);add(dma_activity::COPY_BYTES,count);}
    return count;
}
const char *stage() {return state.debug_stage;}
const char *compact_diag() {return compact_note;}
int ready_before_cleanup() {return state.debug_ready;}
int clock_before_cleanup() {return state.debug_clock;}
bool rmt_done() {return false;} // Compatibility diagnostic: no RMT in MASTER mode.
bool rx_done() {return state.debug_rx_done;}
std::size_t burst_clocks() {return 0;} // Internal clock runs until software stops it.
std::size_t copy_last_dma_snapshot(std::uint8_t *out,std::size_t capacity) {
    if(!out || state.busy)return 0;
    const auto count=capacity<state.snapshot_size?capacity:state.snapshot_size;
    if(count) {std::memcpy(out,state.snapshot,count);add(dma_activity::COPY_BYTES,count);}
    return count;
}
esp_err_t snapshot_error() {return state.snapshot_result;}
const char *mode() {return "parlio_master";}
const char *transport_name() {return "parlio_dma_master";}
bool clock_idle_high() {return true;}
bool warmup_done() {return state.debug_warm_done;}
std::int64_t warmup_elapsed_us() {return state.debug_warm_us;}
std::size_t warmup_received_bytes() {return state.debug_warm_bytes;}
std::int64_t flush_elapsed_us() {return state.debug_flush_us;}
std::uint32_t flush_clocks() {return state.debug_flush_clocks;}
int flush_ready_before() {return state.debug_flush_ready_before;}
int flush_ready_after() {return state.debug_flush_ready_after;}
int flush_clock_before() {return state.debug_flush_clock_before;}
int flush_clock_after() {return state.debug_flush_clock_after;}
bool flush_core_reset() {return state.debug_core_reset;}
bool exclusive_group_reset() {return state.exclusive_group;}
bool group_exclusive_verified() {return state.debug_group_verified;}
bool flush_apb_reset() {return state.debug_apb_reset;}
std::uint32_t rx_write_bits_before() {return state.debug_write_bits_before;}
std::uint32_t rx_write_bits_after() {return state.debug_write_bits_after;}
std::uint32_t rx_read_bits_before() {return state.debug_read_bits_before;}
std::uint32_t rx_read_bits_after() {return state.debug_read_bits_after;}
} // namespace dock_dma_rx

namespace dock_dma_rx {
bool persistent_enabled() {return continuous_policy;}
bool recreate_each_read() {return false;}
bool last_context_recreated() {return state.debug_recreated;}
std::int64_t recreate_elapsed_us() {return state.recreate_us;}
esp_err_t set_optimize_options(const dma_optimize::Options &requested) {
    if(state.busy) return ESP_ERR_INVALID_STATE;
    if(!dma_optimize::valid(requested)) return ESP_ERR_INVALID_ARG;
    opt=requested;return ESP_OK;
}
dma_optimize::Options optimize_options() {return opt;}
esp_err_t read_stream_view(const std::uint8_t **body,std::size_t body_length,const std::uint8_t q[8]) {
    if(!body) return ESP_ERR_INVALID_ARG;
    *body=nullptr;view_request=true;
    const auto result=read_stream(nullptr,body_length,q);
    view_request=false;
    if(result==ESP_OK) {
        if(!view_body || view_length!=body_length) return state.error=ESP_ERR_INVALID_RESPONSE;
        *body=view_body;
    }
    return result;
}
}
