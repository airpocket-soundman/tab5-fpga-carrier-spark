#include "link_profile_steps.hpp"
#include "dock_dma_tx.hpp"
#include "crc32_fast.hpp"
#include "dock_dma_rx.hpp"
#include "dma_tx_pack.hpp"
#include "fixed_data_profile.hpp"
#include "freertos/FreeRTOS.h"
#include <cstring>
#include <cstdio>
#include <algorithm>
#include <atomic>
#include "driver/gpio.h"
#include "driver/parlio_tx.h"
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "soc/gpio_struct.h"
#include "soc/parl_io_struct.h"
#include "soc/gpio_sig_map.h"
#include "soc/parlio_periph.h"
#include "soc/soc_caps.h"
#include "soc/ext_mem_defs.h"
#include "esp_rom_gpio.h"

#if !CONFIG_IDF_TARGET_ESP32P4 || SOC_PARLIO_GROUPS!=1 || SOC_PARLIO_TX_UNITS_PER_GROUP!=1
#error "This experimental remap requires the single ESP32-P4 PARLIO TX unit"
#endif

namespace dock_dma_tx {
namespace {
constexpr gpio_num_t clock_pin=GPIO_NUM_16,dir_pin=GPIO_NUM_51,ready_pin=GPIO_NUM_45;
constexpr gpio_num_t data_pins[8]={GPIO_NUM_18,GPIO_NUM_19,GPIO_NUM_5,GPIO_NUM_3,
                                  GPIO_NUM_4,GPIO_NUM_2,GPIO_NUM_48,GPIO_NUM_47};
constexpr unsigned dma_size=dma_tx_pack::capacity,dma_alignment=128;
constexpr bool pins_match(){for(unsigned i=0;i<8;i++)if(unsigned(data_pins[i])!=fixed_data_profile::pins[i])return false;return true;}
static_assert(pins_match(),"DATAprofile masks and physical pins disagree");
struct State {
    parlio_tx_unit_handle_t unit=nullptr;
    std::uint8_t *payload=nullptr;
    std::uint32_t frequency=0;
    Phase selected_phase=Phase::SampleNegative;
    bool enabled=false,busy=false,done=false,standalone=false;
    esp_err_t error=ESP_OK;
    std::int64_t elapsed_us=0;
    std::uint8_t idle=0;
    const char *stage="not_configured";
    parlio_tx_dock_restore_profile_t restore_profile{};
    bool restore_valid=false;
};
static DRAM_ATTR State state;
static Counters counts;
static bool mem_retain=false,mem_rx_only_reset=false,mem_full_apb_restore_tx=false,mem_compact_restore_guard=false,mem_fault=false;
static bool mem_fast_pack=false,mem_fixed_data_selected=false,mem_fixed_cleanup_pending=false;
static bool gfx_fast_pack_selected=false;
static bool gfx_observation_enabled=true;
static std::uint64_t mem_register_restores=0,mem_restore_failures=0;
static std::uint64_t mem_reuses=0;
static std::atomic<std::uint32_t> mem_isr_callbacks{0};
bool IRAM_ATTR mem_tx_done(parlio_tx_unit_handle_t,const parlio_tx_done_event_data_t *,void *) {
    mem_isr_callbacks.fetch_add(1,std::memory_order_relaxed);
    return false; // Driver owns the completion semaphore/task wakeup.
}
static portMUX_TYPE counter_lock=portMUX_INITIALIZER_UNLOCKED;
void bump(std::uint64_t &value,std::uint64_t amount=1){portENTER_CRITICAL(&counter_lock);value+=amount;portEXIT_CRITICAL(&counter_lock);}

static bool verified=false;
static Debug last_debug;
static bool fixed_policy=false,pads_ready=false,tx_owner=false;
bool mem_fixed_active(){return mem_fixed_data_selected&&mem_retain&&mem_full_apb_restore_tx&&state.standalone;}
bool fixed_data_active(){return fixed_policy||mem_fixed_active();}
static std::uint32_t cpu_profile[8]{},tx_profile[8]{};
static RouteStats routing;
static PhaseStats phases;
static portMUX_TYPE phase_lock=portMUX_INITIALIZER_UNLOCKED;
struct PhaseTimer {unsigned index;bool enabled;std::int64_t begin;explicit PhaseTimer(unsigned i,bool observe):index(i),enabled(observe),begin(observe?esp_timer_get_time():0){}~PhaseTimer(){if(!enabled)return;const auto elapsed=esp_timer_get_time()-begin;portENTER_CRITICAL(&phase_lock);phases.us[index]+=elapsed;phases.timer_calls+=2;portEXIT_CRITICAL(&phase_lock);}};
void data_oe(bool enable) {
    if(enable){GPIO.enable_w1ts.val=fixed_data_profile::low_mask;GPIO.enable1_w1ts.val=fixed_data_profile::high_mask;++routing.oe_enables;}
    else {GPIO.enable_w1tc.val=fixed_data_profile::low_mask;GPIO.enable1_w1tc.val=fixed_data_profile::high_mask;++routing.oe_disables;}
}
bool verify_data(bool transmit,bool enabled) {
    bool ok=fixed_data_profile::oe(GPIO.enable.val,GPIO.enable1.val,enabled);
    for(unsigned i=0;i<8;i++)ok=ok && GPIO.func_out_sel_cfg[data_pins[i]].val==(transmit?tx_profile[i]:cpu_profile[i]);
    if(enabled)routing.oe_on_verified=ok;else routing.oe_off_verified=ok;
    if(!ok)++routing.guard_failures;
    return ok;
}
esp_err_t initialize_data_pads() {
    if(pads_ready)return ESP_OK;
    gpio_config_t cfg{};for(auto pin:data_pins)cfg.pin_bit_mask|=1ULL<<pin;cfg.mode=GPIO_MODE_INPUT;cfg.pull_up_en=GPIO_PULLUP_DISABLE;cfg.pull_down_en=GPIO_PULLDOWN_DISABLE;
    auto result=gpio_config(&cfg);if(result!=ESP_OK)return result;
    for(auto pin:data_pins){gpio_io_config_t io{};result=gpio_get_io_config(pin,&io);if(result!=ESP_OK)return result;if(!io.ie || io.pu || io.pd || io.od || io.oe)return ESP_ERR_INVALID_STATE;}
    gpio_func_out_sel_cfg_reg_t cpu{};cpu.out_sel=SIG_GPIO_OUT_IDX;cpu.oen_sel=1;
    if(cpu.val!=fixed_data_profile::matrix(SIG_GPIO_OUT_IDX))return ESP_ERR_NOT_SUPPORTED;
    for(unsigned i=0;i<8;i++){const auto signal=parlio_periph_signals.groups[0].tx_units[0].data_sigs[i];if(signal<0 || signal>255)return ESP_ERR_NOT_SUPPORTED;auto tx=cpu;tx.out_sel=signal;if(tx.val!=fixed_data_profile::matrix(signal))return ESP_ERR_NOT_SUPPORTED;cpu_profile[i]=cpu.val;tx_profile[i]=tx.val;}
    data_oe(false);pads_ready=true;tx_owner=false;
    for(unsigned i=0;i<8;i++)GPIO.func_out_sel_cfg[data_pins[i]].val=cpu_profile[i];
    ++routing.installs;return verify_data(false,false)?ESP_OK:ESP_ERR_INVALID_STATE;
}
esp_err_t select_data(bool transmit) {
    data_oe(false);
    if(tx_owner!=transmit){for(unsigned i=0;i<8;i++)GPIO.func_out_sel_cfg[data_pins[i]].val=transmit?tx_profile[i]:cpu_profile[i];tx_owner=transmit;++routing.installs;}
    else ++routing.hits;
    return verify_data(transmit,false)?ESP_OK:ESP_ERR_INVALID_STATE;
}

void snapshot(unsigned index) {
    auto *r=last_debug.registers[index];r[0]=PARL_IO.tx_clk_cfg.val;r[1]=PARL_IO.tx_genrl_cfg.val;r[2]=PARL_IO.tx_data_cfg.val;r[3]=PARL_IO.tx_start_cfg.val;r[4]=PARL_IO.tx_st0.val;r[5]=GPIO.func_out_sel_cfg[clock_pin].val;r[6]=gpio_get_level(clock_pin);last_debug.captured[index]=true;
}

bool phase_readback(std::uint32_t out[3]) {
    out[0]=PARL_IO.tx_clk_cfg.tx_clk_i_inv;out[1]=PARL_IO.tx_clk_cfg.tx_clk_o_inv;out[2]=GPIO.func_out_sel_cfg[clock_pin].out_inv_sel;
    const auto expected=state.selected_phase==Phase::SamplePositive?1u:0u;
    return out[0]==expected && out[1]==expected && out[2]==0 && GPIO.func_out_sel_cfg[clock_pin].out_sel==parlio_periph_signals.groups[0].tx_units[0].clk_out_sig;
}
esp_err_t restore_bus(bool clock_low_output) {
    esp_err_t first=ESP_OK;
    auto remember=[&first](esp_err_t result){if(first==ESP_OK && result!=ESP_OK)first=result;};
    // PreloadLOW before selecting GPIO output, avoiding a restoration rise.
    remember(gpio_set_level(clock_pin,0));
    remember(gpio_set_direction(clock_pin,clock_low_output?GPIO_MODE_OUTPUT:GPIO_MODE_INPUT));
    if(fixed_data_active() && pads_ready && clock_low_output) {data_oe(false);return first!=ESP_OK?first:(verify_data(tx_owner,false)?ESP_OK:ESP_ERR_INVALID_STATE);}
    for(auto pin:data_pins) {
        remember(gpio_set_direction(pin,GPIO_MODE_INPUT));
        // Restore the CPU data source WITHOUT ever re-enabling the output.
        // The direct CPU backend only changes GPIO.enable bits later.
        gpio_func_out_sel_cfg_reg_t output{};
        output.out_sel=SIG_GPIO_OUT_IDX;output.oen_sel=1;
        GPIO.func_out_sel_cfg[pin].val=output.val;
    }
    pads_ready=false;tx_owner=false;
    return first;
}
esp_err_t stop_unit() {
    if(!state.enabled)return ESP_OK;
    const auto result=parlio_tx_unit_disable(state.unit);
    if(result==ESP_OK){state.enabled=false;bump(counts.disables);}
    return result;
}
// The next list, packed while the device draws the one before it. Only an exact match is sent:
// the same buffer, length and request header (with its sequence number).
// The memory of both is reserved at link time: after many pictures and captures the heap has no
// block of this size left, and a new connection failed.
alignas(dma_alignment) DRAM_ATTR std::uint8_t reserved[2][dma_size];
bool is_reserved(const std::uint8_t *p) {return p==reserved[0] || p==reserved[1];}
struct {std::uint8_t *payload=reserved[1],*wire=nullptr;std::size_t length=0;std::uint8_t header[8]{};bool valid=false;} ahead;
// The same bytes past the cache. The bytes to send are written here: now and then (once in some
// 100000 lists) the write-back left one 64 byte line of them out and the DMA sent the line of an older list.
std::uint8_t *direct(std::uint8_t *p) {return reinterpret_cast<std::uint8_t *>(reinterpret_cast<std::uintptr_t>(p)+SOC_NON_CACHEABLE_OFFSET);}
void free_payload() {
    ahead.valid=false;if(!is_reserved(state.payload))heap_caps_free(state.payload);
    state.payload=nullptr;
}
std::atomic<unsigned> wanted_burst{16},wanted_priority{0};
esp_err_t create_unit() {
    if(state.unit){if(mem_rx_only_reset||mem_full_apb_restore_tx)++mem_reuses;return ESP_OK;}
    const std::size_t capacity=state.standalone?dma_tx_pack::mem_capacity:dma_size;
    if(!state.payload) {
        if(state.standalone)state.payload=static_cast<std::uint8_t *>(heap_caps_aligned_calloc(
            dma_alignment,1,capacity,MALLOC_CAP_INTERNAL|MALLOC_CAP_DMA|MALLOC_CAP_8BIT));
        else {state.payload=reserved[0];ahead.payload=reserved[1];std::memset(state.payload,0,dma_size);}
        if(!state.payload)return ESP_ERR_NO_MEM;
        // Nothing of the two buffers may be left in the cache to be written back later.
        for(auto *p:{state.payload,ahead.payload})(void)esp_cache_msync(p,p==ahead.payload?dma_size:capacity,ESP_CACHE_MSYNC_FLAG_DIR_C2M|ESP_CACHE_MSYNC_FLAG_INVALIDATE);
        bump(counts.allocations);
    }
    else if(mem_retain)++mem_reuses;
    parlio_tx_unit_config_t config{};
    config.clk_src=state.frequency==500000?PARLIO_CLK_SRC_XTAL:PARLIO_CLK_SRC_PLL_F160M;
    config.clk_in_gpio_num=GPIO_NUM_NC;config.output_clk_freq_hz=state.frequency;
    config.data_width=16;
    for(auto &pin:config.data_gpio_nums)pin=GPIO_NUM_NC;
    // Output pins stay unmapped during creation; attach only in request phase.
    config.clk_out_gpio_num=GPIO_NUM_NC;config.valid_gpio_num=GPIO_NUM_NC;
    config.trans_queue_depth=1;config.max_transfer_size=capacity;
    config.dma_burst_size=wanted_burst;
    config.sample_edge=state.selected_phase==Phase::SampleNegative?PARLIO_SAMPLE_EDGE_NEG:PARLIO_SAMPLE_EDGE_POS;
    config.bit_pack_order=PARLIO_BIT_PACK_ORDER_LSB;
    config.flags.io_loop_back=true; // Preserve data/clock input paths for RX.
    auto result=parlio_new_tx_unit(&config,&state.unit);
    if(result==ESP_OK){
        bump(counts.unit_allocations);
        parlio_tx_event_callbacks_t callbacks{};callbacks.on_trans_done=mem_tx_done;
        result=parlio_tx_unit_register_event_callbacks(state.unit,&callbacks,nullptr);
    }
    if(result==ESP_OK)(void)parlio_tx_unit_dock_set_priority(state.unit,wanted_priority);
    if(result==ESP_OK)result=parlio_tx_unit_dock_internal_cs_gate(state.unit);
    if(result==ESP_OK && mem_full_apb_restore_tx){result=parlio_tx_unit_dock_prepare_restore(state.unit,state.selected_phase==Phase::SamplePositive,&state.restore_profile);state.restore_valid=result==ESP_OK;}
    if(result==ESP_OK && !state.standalone && !dock_dma_rx::owns_pair(parlio_tx_unit_dock_base(state.unit)))result=ESP_ERR_INVALID_STATE;
    verified=result==ESP_OK;
    return result;
}
esp_err_t attach_output() {
    // GPIO APIs first. Internal CS gates TXclock LOW while transaction idle;
    // TX may remain enabled, but no next transaction is queued during handoff.
    auto result=gpio_set_level(clock_pin,0);
    if(result!=ESP_OK)return result;
    result=gpio_set_direction(clock_pin,GPIO_MODE_INPUT_OUTPUT);
    if(result!=ESP_OK)return result;
    if(fixed_data_active()) {
        if(mem_fixed_active())mem_fixed_cleanup_pending=true;
        result=initialize_data_pads();if(result!=ESP_OK)return result;
        result=select_data(true);if(result!=ESP_OK)return result;
        // MEM owns DATA only in request direction. Recheck immediately before
        // enabling outputs; CLK input is enabled by the INPUT_OUTPUT setup.
        if(mem_fixed_active()&&(gpio_get_level(dir_pin)!=0||gpio_get_level(ready_pin)!=0||gpio_get_level(clock_pin)!=0||GPIO.func_out_sel_cfg[clock_pin].out_sel!=SIG_GPIO_OUT_IDX||GPIO.func_out_sel_cfg[clock_pin].out_inv_sel))return ESP_ERR_INVALID_STATE;
        data_oe(true);if(!verify_data(true,true))return ESP_ERR_INVALID_STATE;
    } else {
    for(unsigned i=0;i<8;i++) {
        result=gpio_set_direction(data_pins[i],GPIO_MODE_INPUT_OUTPUT);
        if(result!=ESP_OK)return result;
        esp_rom_gpio_connect_out_signal(data_pins[i],
            parlio_periph_signals.groups[0].tx_units[0].data_sigs[i],false,false);
    }
    }
    esp_rom_gpio_connect_out_signal(clock_pin,
        parlio_periph_signals.groups[0].tx_units[0].clk_out_sig,false,false);
    return ESP_OK;
}
} // namespace

esp_err_t configure(std::uint32_t frequency,Phase selected_phase) {
    if(state.busy)return state.error=ESP_ERR_INVALID_STATE;
    if(!rounded_frequency_hz(frequency) ||
       (selected_phase!=Phase::SampleNegative && selected_phase!=Phase::SamplePositive))
        return state.error=ESP_ERR_INVALID_ARG;
    if(state.unit && (state.frequency!=frequency || state.selected_phase!=selected_phase))
        return state.error=ESP_ERR_INVALID_STATE;
    state.frequency=frequency;state.selected_phase=selected_phase;
    state.stage="configured";return state.error=ESP_OK;
}

static esp_err_t write_impl(const std::uint8_t *request,std::size_t length,bool standalone,std::uint8_t *sum_list=nullptr) {
    if(!request || length<8 || length>(standalone?dma_tx_pack::mem_max_bytes:dma_tx_pack::max_bytes))return state.error=ESP_ERR_INVALID_ARG;
    // GFX: needs the warmed continuous RX session. MEM probe (standalone): no RX unit may exist at all (exclusive group).
    if(mem_fault || (mem_retain && !standalone))return state.error=ESP_ERR_INVALID_STATE;
    if(!standalone && !dock_dma_rx::warm_session())return state.error=ESP_ERR_INVALID_STATE;
    if(state.busy || !state.frequency)return state.error=ESP_ERR_INVALID_STATE;
    if(state.unit && state.standalone!=standalone)return state.error=ESP_ERR_INVALID_STATE;
    state.standalone=standalone;
    const bool observe=standalone || gfx_observation_enabled;
    const auto started=esp_timer_get_time();state.busy=true;state.done=false;last_debug={};link_steps::mark(link_steps::Request);
    state.stage="check_request_phase";
    auto result=gpio_input_enable(dir_pin);
    if(result==ESP_OK)result=gpio_input_enable(clock_pin);
    if(result==ESP_OK && (gpio_get_level(dir_pin)!=0 || gpio_get_level(ready_pin)!=0 || gpio_get_level(clock_pin)!=0))
        result=ESP_ERR_INVALID_STATE;
    if(result==ESP_OK) {PhaseTimer timer(0,observe);state.stage="create_tx_unit";result=create_unit();if(result==ESP_OK && !pair_verified())result=ESP_ERR_INVALID_STATE;}
    if(result==ESP_OK) {
        PhaseTimer timer(1,observe);
        // Only length bytes are transmitted. The aligned allocation covers
        // all cache/DMA alignment padding and is not changed during the DMA.
        const auto capacity=standalone?dma_tx_pack::mem_capacity:dma_size;
        const auto limit=standalone?dma_tx_pack::mem_max_bytes:dma_tx_pack::max_bytes;
        const bool fast_pack=standalone?(mem_retain&&mem_fast_pack):gfx_fast_pack_selected;
        bool used_optimized=false;
        bool packed=false;
        const bool ready_made=sum_list && ahead.valid && ahead.wire==sum_list && ahead.length==length && !std::memcmp(ahead.header,sum_list,8);
        ahead.valid=false;
        if(ready_made) {std::swap(state.payload,ahead.payload);packed=used_optimized=true;++link_steps::totals.packed_ahead;}
        else if(sum_list) { // the same bytes as pack(), with the CRC worked out on the way
            const auto end=length-4;used_optimized=true;
            packed=dma_tx_pack::pack(sum_list,8,direct(state.payload),capacity,limit);
            const auto crc=crc32_fast::spread(crc32_fast::update(0,sum_list+2,1),direct(state.payload)+16,sum_list+8,end-8);
            for(unsigned i=0;i<4;++i) {sum_list[end+i]=std::uint8_t(crc>>(8*i));direct(state.payload)[2*(end+i)]=sum_list[end+i];direct(state.payload)[2*(end+i)+1]=0;}
        } else packed=fast_pack?dma_tx_pack::pack_optimized(request,length,direct(state.payload),capacity,limit,&used_optimized):dma_tx_pack::pack(request,length,direct(state.payload),capacity,limit);
        if(!standalone) {
            last_debug.gfx_pack_observed=packed;
            last_debug.gfx_fast_pack_selected=gfx_fast_pack_selected;
            last_debug.gfx_fast_pack_actual=packed&&used_optimized;
        }
        if(!packed)result=ESP_ERR_INVALID_SIZE;
        bump(counts.copy_bytes,2*length);
        last_debug.total_packed_bytes=2*length;last_debug.packed_bytes=observe?std::min<std::size_t>(2*length,sizeof(last_debug.packed)):0;
        if(observe){std::memcpy(last_debug.packed,direct(state.payload),last_debug.packed_bytes);bump(counts.copy_bytes,last_debug.packed_bytes);snapshot(0);}
        state.idle=request[length-1];
    }
    link_steps::mark(link_steps::Pack);
    if(result==ESP_OK && !state.enabled) {
        PhaseTimer timer(3,observe);state.stage="enable_tx";result=parlio_tx_unit_enable(state.unit);
        if(result==ESP_OK){state.enabled=true;bump(counts.enables);}
    }
    if(result==ESP_OK) {
        PhaseTimer timer(2,observe);
        // Disabled TX output was physicallyHIGH in the controlled capture.
        // Enable/resynchronize whileCLK remains GPIOLOW and unmapped first.
        if(observe){snapshot(2);}
        state.stage="attach_tx_gpio";result=attach_output();
        if(observe){snapshot(1);}
        if(result==ESP_OK && gpio_get_level(clock_pin)!=0){state.stage="attached_tx_clock_not_low";result=ESP_ERR_INVALID_STATE;}
    }
    if(result==ESP_OK) {
        last_debug.before_phase_verified=phase_readback(last_debug.before_submit);
        if(!last_debug.before_phase_verified){state.stage="before_submit_phase_readback_failed";result=ESP_ERR_INVALID_STATE;}
    }
    if(result==ESP_OK) {
        PhaseTimer timer(4,observe);parlio_transmit_config_t transmit{};transmit.idle_value=request[length-1];
        transmit.flags.queue_nonblocking=1;
        state.stage="transmit_exact_bits";
        // IDF5.5.2 synchronously spins until the DMA FIFO is ready inside this
        // call. No finite whole-call deadline is claimed for that SDK loop.
        link_steps::mark(link_steps::TxSetup);
        if(sum_list)dock_dma_rx::link_moves_bytes(true);
        link_steps::mark(link_steps::TxBus);
        __asm__ __volatile__("fence iorw,iorw":::"memory");
        result=parlio_tx_unit_transmit(state.unit,state.payload,length*16,&transmit);
        if(result==ESP_OK){bump(counts.transmits);bump(counts.bytes,length);bump(counts.dma_bytes,2*length);
            last_debug.submit_phase_verified=phase_readback(last_debug.after_submit);
            if(!last_debug.submit_phase_verified){state.stage="submit_phase_readback_failed";result=ESP_ERR_INVALID_STATE;}
        }
    }
    if(result==ESP_OK) {
        PhaseTimer timer(5,observe);state.stage="wait_tx_done";result=parlio_tx_unit_wait_all_done(state.unit,50);
        state.done=result==ESP_OK;if(state.done)bump(counts.completions);if(observe)snapshot(3);
        if(result==ESP_OK){last_debug.complete_phase_verified=phase_readback(last_debug.after_complete);if(!last_debug.complete_phase_verified){state.stage="complete_phase_readback_failed";result=ESP_ERR_INVALID_STATE;}}
    }
    link_steps::mark(link_steps::TxWire);
    if(result==ESP_OK) {
        PhaseTimer timer(6,observe);
        // FPGA sees physicalCLK through its27MHz synchronizer. Keep the last
        // CRC byte stable beyond the final external edge and delayed sample.
        state.stage="hold_last_crc_byte";esp_rom_delay_us(2);
    }
    {PhaseTimer timer(7,observe);
    if(result!=ESP_OK)stop_unit();
    const auto restored=restore_bus(true);
    if(result==ESP_OK && restored!=ESP_OK){state.stage="release_tx_gpio";result=restored;}
    // Every path releases data before its caller is allowed to selectDIR=1.
    esp_rom_delay_us(2);}
    if(result==ESP_OK)state.stage="complete";
    uint64_t folded[8];parlio_tx_dock_counts64(folded);
    state.elapsed_us=esp_timer_get_time()-started;state.error=result;state.busy=false;
    if(mem_retain && result!=ESP_OK)mem_fault=true;
    return result;
}

esp_err_t write(const std::uint8_t *request,std::size_t length) {return write_impl(request,length,false);}
void pack_ahead(std::uint8_t *wire,std::size_t length,const std::uint8_t header[8]) {
    ahead.valid=false;
    if(!wire || (reinterpret_cast<std::uintptr_t>(wire)&3) || length<14 || length>dma_tx_pack::max_bytes)return;
    if(!dma_tx_pack::pack(header,8,direct(ahead.payload),dma_size,dma_tx_pack::max_bytes))return;
    const auto end=length-4;
    const auto crc=crc32_fast::spread(crc32_fast::update(0,header+2,1),direct(ahead.payload)+16,wire+8,end-8);
    for(unsigned i=0;i<4;++i) {wire[end+i]=std::uint8_t(crc>>(8*i));direct(ahead.payload)[2*(end+i)]=wire[end+i];direct(ahead.payload)[2*(end+i)+1]=0;}
    std::memcpy(ahead.header,header,8);ahead.wire=wire;ahead.length=length;ahead.valid=true;
}
void drop_ahead() {ahead.valid=false;}
void set_dma(unsigned burst,unsigned priority) {wanted_burst=burst;wanted_priority=priority;}
std::uint32_t starved() {return parlio_tx_dock_starved();}
const char *sent_list_check(const std::uint8_t *wire,std::size_t length) {
    static char text[260];
    if(!state.payload || !wire || length<14 || 2*length>dma_size)return "no copy";
    const auto *sent=direct(state.payload);
    const auto wrong=[&](std::size_t i) {return sent[2*i]!=wire[i] || sent[2*i+1];};
    unsigned count=0;std::size_t first=0,last=0;
    for(std::size_t i=0;i<length;++i)if(wrong(i)) {if(!count++)first=i;last=i;}
    if(!count)return "memory right";
    int n=std::snprintf(text,sizeof text,"memory wrong: %u of %u bytes, packed offset %u..%u, at %p, other copy %p, wire %p:",count,unsigned(length),
        unsigned(2*first),unsigned(2*last+1),static_cast<void *>(state.payload),static_cast<void *>(ahead.payload),static_cast<const void *>(wire));
    const auto from=(2*first)&~std::size_t(3);
    for(unsigned i=0;i<6 && n<int(sizeof text)-20;++i) {std::uint32_t v;std::memcpy(&v,sent+from+4*i,4);
        const auto at=from/2+2*i;n+=std::snprintf(text+n,sizeof text-n," %08x/%02x%02x",unsigned(v),wire[at+1],wire[at]);}
    return text;
}
esp_err_t write_list(std::uint8_t *wire,std::size_t length) {
    if(!wire || (reinterpret_cast<std::uintptr_t>(wire)&3) || length<14)return state.error=ESP_ERR_INVALID_ARG;
    crc32_fast::build();const auto result=write_impl(wire,length,false,wire);
    dock_dma_rx::link_moves_bytes(false);return result;
}
esp_err_t select_gfx_fast_pack(bool selected) {
    if(state.busy || state.unit || state.payload)return ESP_ERR_INVALID_STATE;
    gfx_fast_pack_selected=selected;
    last_debug.gfx_pack_observed=false;last_debug.gfx_fast_pack_selected=false;last_debug.gfx_fast_pack_actual=false;
    return ESP_OK;
}
bool gfx_fast_pack(){return gfx_fast_pack_selected;}
bool observation_enabled(){return gfx_observation_enabled;}
esp_err_t select_observation(bool enabled){
    if(state.busy || state.unit || state.payload)return ESP_ERR_INVALID_STATE;
    gfx_observation_enabled=enabled;return ESP_OK;
}
bool gfx_pack_observed(){return last_debug.gfx_pack_observed;}
bool gfx_fast_pack_actual(){return last_debug.gfx_pack_observed&&last_debug.gfx_fast_pack_actual;}
const char *gfx_fast_pack_path(){
    if(!last_debug.gfx_pack_observed)return "not_observed";
    if(!last_debug.gfx_fast_pack_selected)return "bytewise";
    return last_debug.gfx_fast_pack_actual?"word32":"bytewise_fallback";
}
esp_err_t write_standalone(const std::uint8_t *request,std::size_t length) {return write_impl(request,length,true);}
// Deletes the one-shot unit and payload but never touches the pads: write_impl already restored the bus
// (data inputs, CLK = GPIO output LOW) on every path, and the caller still drives DIR/CLK.
void release_standalone() {
    if(state.busy || !state.standalone)return;
    esp_err_t first=stop_unit();
    if(first==ESP_OK && (mem_rx_only_reset||mem_full_apb_restore_tx) && state.unit){
        // Do not keep an interrupted/queued transaction across an RX reset.
        first=parlio_tx_unit_wait_all_done(state.unit,0);
        if(first==ESP_OK && !parlio_tx_unit_dock_idle(state.unit))first=ESP_ERR_INVALID_STATE;
        if(first==ESP_OK)return;
    }
    if(first==ESP_OK && state.unit) {first=parlio_del_tx_unit(state.unit);if(first==ESP_OK){state.unit=nullptr;state.restore_valid=false;bump(counts.deletes);verified=false;}}
    if(first==ESP_OK && state.payload && !mem_retain){free_payload();bump(counts.payload_frees);}
    if(first!=ESP_OK){state.error=first;mem_fault=true;}
    else {state.frequency=0;state.standalone=false;}
}

void shutdown() {
    if(state.busy){mem_fault=true;return;}
    mem_retain=false;mem_rx_only_reset=false;mem_full_apb_restore_tx=false;mem_compact_restore_guard=false;mem_fast_pack=false;mem_fixed_data_selected=false;
    // Only an actually installed MEM fixed route requires pin cleanup without
    // a context. Preserve the old configuration-only no-GPIO behavior otherwise.
    if(!state.unit && !state.payload && !mem_fixed_cleanup_pending){state.frequency=0;state.standalone=false;mem_fault=false;verified=false;return;}
    const auto stopped=stop_unit();const auto restored=restore_bus(false);
    esp_err_t cleanup=ESP_OK;
    if(mem_fixed_cleanup_pending){
        cleanup=restored;
        if(cleanup==ESP_OK){
            if(!fixed_data_profile::oe(GPIO.enable.val,GPIO.enable1.val,false))cleanup=ESP_ERR_INVALID_STATE;
            for(auto pin:data_pins){
                if(GPIO.func_out_sel_cfg[pin].val!=fixed_data_profile::matrix(SIG_GPIO_OUT_IDX))cleanup=ESP_ERR_INVALID_STATE;
                gpio_io_config_t io{};const auto checked=gpio_get_io_config(pin,&io);
                if(checked!=ESP_OK){cleanup=checked;continue;}
                if(!io.ie||io.oe||io.pu||io.pd||io.od)cleanup=ESP_ERR_INVALID_STATE;
            }
        }
        if(cleanup==ESP_OK)mem_fixed_cleanup_pending=false;
    }
    if(stopped!=ESP_OK||cleanup!=ESP_OK){state.error=stopped!=ESP_OK?stopped:cleanup;state.frequency=0;mem_fault=true;return;}
    if(state.unit) {
        // The project-local driver must initialize unusedGPIO records toNC;
        // unpatchedIDF5.5.2 mistakenly retainsGPIO0 for valid_gpio=-1.
        const auto result=parlio_del_tx_unit(state.unit);
        if(result!=ESP_OK){state.error=result;state.frequency=0;return;}
        state.unit=nullptr;state.restore_valid=false;bump(counts.deletes);verified=false;
    }
    if(state.payload){free_payload();bump(counts.payload_frees);}
    state.frequency=0;state.standalone=false;mem_fault=false;
}
std::uint32_t rounded_frequency_hz(std::uint32_t requested) {
#if CONFIG_DOCK_GPU_TX_HIGH_RATES
    if(requested==10000000 || requested==16000000 || requested==20000000 || requested==32000000 || requested==40000000)return requested;
#endif
#if CONFIG_DOCK_MEM_PROBE_DMA
    if(requested==8000000 || requested==10000000)return requested; // Explicit MEM diagnostic only.
#endif
#if CONFIG_DOCK_GPU_TX8_EXPERIMENTAL
    if(requested==8000000)return requested; // GFX opt-in; no MEM framing or preamble substitution.
#endif
    return requested==500000 || requested==1000000 || requested==2000000 || requested==5000000 ? requested:0;
}
esp_err_t select_fixed_route(bool selected){if(mem_fixed_data_selected||mem_fixed_cleanup_pending||state.busy || state.unit || state.payload)return ESP_ERR_INVALID_STATE;fixed_policy=selected;return ESP_OK;}
bool fixed_route(){return fixed_policy;}
bool fixed_data_ready(){return fixed_policy && pads_ready;}
esp_err_t set_managed_data_oe(bool output) {
    if(!fixed_data_active() || !pads_ready)return ESP_ERR_INVALID_STATE;
    if(output && (tx_owner || GPIO.func_out_sel_cfg[clock_pin].out_sel!=SIG_GPIO_OUT_IDX || GPIO.func_out_sel_cfg[clock_pin].out_inv_sel || gpio_get_level(dir_pin)!=0 || gpio_get_level(ready_pin)!=0 || (GPIO.out.val&(1u<<clock_pin))))return ESP_ERR_INVALID_STATE;
    data_oe(output);return verify_data(tx_owner,output)?ESP_OK:ESP_ERR_INVALID_STATE;
}
esp_err_t prepare_gpio_request() {
    if(!fixed_policy || !pads_ready)return ESP_OK;
    PhaseTimer timer(2,gfx_observation_enabled);
    if(GPIO.func_out_sel_cfg[clock_pin].out_sel!=SIG_GPIO_OUT_IDX || GPIO.func_out_sel_cfg[clock_pin].out_inv_sel || (GPIO.out.val&(1u<<clock_pin)) || gpio_get_level(dir_pin)!=0)return ESP_ERR_INVALID_STATE;
    return select_data(false);
}
esp_err_t restore_fixed_tx_data() {
    if(!fixed_policy || !pads_ready || !state.unit)return ESP_OK;
    PhaseTimer timer(2,gfx_observation_enabled);
    if(GPIO.func_out_sel_cfg[clock_pin].out_sel!=SIG_GPIO_OUT_IDX || GPIO.func_out_sel_cfg[clock_pin].out_inv_sel || (GPIO.out.val&(1u<<clock_pin)) || gpio_get_level(dir_pin)!=0)return ESP_ERR_INVALID_STATE;
    return select_data(true);
}
RouteStats route_stats(){auto value=routing;value.fixed=fixed_policy;value.pads_ready=pads_ready;value.tx_owner=tx_owner;return value;}
PhaseStats phase_stats(){PhaseStats value;portENTER_CRITICAL(&phase_lock);value=phases;portEXIT_CRITICAL(&phase_lock);return value;}
Counters counters(){Counters value;portENTER_CRITICAL(&counter_lock);value=counts;portEXIT_CRITICAL(&counter_lock);return value;}
Debug debug(){return last_debug;}
bool pair_verified(){return verified && state.unit && (state.standalone || dock_dma_rx::owns_pair(parlio_tx_unit_dock_base(state.unit)));}
std::uint32_t frequency_hz(){return state.frequency;}
Phase phase(){return state.selected_phase;}
const char *phase_name(){return state.selected_phase==Phase::SampleNegative?"sample_negative":"sample_positive";}
bool configured(){return state.frequency!=0;}
bool initialized(){return state.unit!=nullptr;}
const void *mem_idle_unit_base(){return (mem_rx_only_reset||mem_full_apb_restore_tx) && !mem_fault && !state.busy && !state.enabled && state.standalone && parlio_tx_unit_dock_idle(state.unit)?parlio_tx_unit_dock_base(state.unit):nullptr;}
const void *mem_owned_unit_base(){return mem_compact_restore_guard&&mem_full_apb_restore_tx&&!mem_fault&&!state.busy&&!state.enabled&&state.standalone&&state.unit?parlio_tx_unit_dock_base(state.unit):nullptr;}
esp_err_t mem_restore_after_apb(const parlio_dock_pair_guard *guard){
    auto failed=[](esp_err_t e){bump(mem_restore_failures);mem_fault=true;state.stage="apb_tx_restore_failed";return state.error=e;};
    const bool compact=guard!=nullptr;
    if(!mem_full_apb_restore_tx||!state.restore_valid||(compact?!mem_owned_unit_base():!mem_idle_unit_base()))return failed(ESP_ERR_INVALID_STATE);
    std::uint32_t matrix,level,data_matrix[8];
    if(compact){
        gpio_func_out_sel_cfg_reg_t clk{};clk.val=GPIO.func_out_sel_cfg[clock_pin].val;matrix=clk.val;
        const auto en=GPIO.enable.val,en1=GPIO.enable1.val;level=GPIO.out.val&(1u<<clock_pin);
        if(clk.out_sel!=SIG_GPIO_OUT_IDX||clk.out_inv_sel||clk.oen_inv_sel||!(en&(1u<<clock_pin))||!fixed_data_profile::oe(en,en1,false))return failed(ESP_ERR_INVALID_STATE);
        for(unsigned i=0;i<8;i++){gpio_func_out_sel_cfg_reg_t cfg{};cfg.val=GPIO.func_out_sel_cfg[data_pins[i]].val;if(!cfg.oen_sel||cfg.oen_inv_sel)return failed(ESP_ERR_INVALID_STATE);data_matrix[i]=cfg.val;}
    }else{
        matrix=GPIO.func_out_sel_cfg[clock_pin].val;level=GPIO.out.val&(1u<<clock_pin);
        if(GPIO.func_out_sel_cfg[clock_pin].out_sel!=SIG_GPIO_OUT_IDX||GPIO.func_out_sel_cfg[clock_pin].out_inv_sel||GPIO.func_out_sel_cfg[clock_pin].oen_inv_sel||!(GPIO.enable.val&(1u<<clock_pin))||!fixed_data_profile::oe(GPIO.enable.val,GPIO.enable1.val,false))return failed(ESP_ERR_INVALID_STATE);
        for(unsigned i=0;i<8;i++){const auto &cfg=GPIO.func_out_sel_cfg[data_pins[i]];if(!cfg.oen_sel||cfg.oen_inv_sel)return failed(ESP_ERR_INVALID_STATE);data_matrix[i]=cfg.val;}
    }
    const auto result=compact?parlio_tx_unit_dock_restore_guarded(state.unit,&state.restore_profile,*guard):parlio_tx_unit_dock_restore_after_apb(state.unit,&state.restore_profile);
    if(result!=ESP_OK)return failed(result);
    if(compact){
        const auto after_matrix=GPIO.func_out_sel_cfg[clock_pin].val,after_out=GPIO.out.val,after_en=GPIO.enable.val,after_en1=GPIO.enable1.val;
        if(after_matrix!=matrix||(after_out&(1u<<clock_pin))!=level||!(after_en&(1u<<clock_pin))||!fixed_data_profile::oe(after_en,after_en1,false))return failed(ESP_ERR_INVALID_STATE);
    }else if(GPIO.func_out_sel_cfg[clock_pin].val!=matrix||(GPIO.out.val&(1u<<clock_pin))!=level||!(GPIO.enable.val&(1u<<clock_pin))||!fixed_data_profile::oe(GPIO.enable.val,GPIO.enable1.val,false))return failed(ESP_ERR_INVALID_STATE);
    for(unsigned i=0;i<8;i++)if(GPIO.func_out_sel_cfg[data_pins[i]].val!=data_matrix[i])return failed(ESP_ERR_INVALID_STATE);
    bump(mem_register_restores);state.stage="apb_tx_restored";return state.error=ESP_OK;
}
bool mem_quiescent(){if(mem_fixed_cleanup_pending&&!mem_fixed_data_selected)return false;if(mem_idle_unit_base())return state.payload && state.frequency;return !state.unit&&(!state.payload||mem_retain)&&!state.enabled&&!state.busy&&!state.frequency&&!state.standalone&&!mem_fault;}
esp_err_t mem_select_fast_pack(bool selected){
    if(state.unit||state.payload||state.enabled||state.busy||state.frequency||state.standalone)return ESP_ERR_INVALID_STATE;
    mem_fast_pack=selected;return ESP_OK;
}
esp_err_t mem_select_fixed_data(bool selected){
    if(mem_fault||mem_retain||mem_fixed_cleanup_pending||state.unit||state.payload||state.enabled||state.busy||state.frequency||state.standalone)return ESP_ERR_INVALID_STATE;
    mem_fixed_data_selected=selected;return ESP_OK;
}
bool mem_fixed_data_ready(){return mem_fixed_active()&&pads_ready;}
esp_err_t mem_session_begin(bool retain,bool rx_only_reset,bool full_apb_restore_tx,bool compact_restore_guard){
    if(mem_fixed_data_selected&&(!retain||!full_apb_restore_tx))return ESP_ERR_INVALID_ARG;
    if(compact_restore_guard&&!full_apb_restore_tx)return ESP_ERR_INVALID_ARG;
    if((rx_only_reset && full_apb_restore_tx)||((rx_only_reset||full_apb_restore_tx)&&!retain))return ESP_ERR_INVALID_ARG;
    if(mem_fixed_cleanup_pending||state.unit||state.payload||state.enabled||state.busy||state.frequency||state.standalone)return ESP_ERR_INVALID_STATE;
    mem_retain=retain;mem_rx_only_reset=rx_only_reset;mem_full_apb_restore_tx=full_apb_restore_tx;mem_compact_restore_guard=compact_restore_guard;mem_fault=false;mem_reuses=0;return ESP_OK;
}
esp_err_t mem_session_end(){
    if(state.busy)return ESP_ERR_INVALID_STATE;
    shutdown();
    if(mem_fixed_cleanup_pending||state.unit||state.payload||state.enabled)return state.error==ESP_OK?ESP_ERR_INVALID_STATE:state.error;
    mem_fault=false;return ESP_OK;
}
MemSessionStats mem_session_stats(){std::uint64_t restored,failed;portENTER_CRITICAL(&counter_lock);restored=mem_register_restores;failed=mem_restore_failures;portEXIT_CRITICAL(&counter_lock);return {mem_retain,state.busy||state.enabled,state.payload!=nullptr,state.unit!=nullptr,mem_fault,mem_reuses,mem_isr_callbacks.load(std::memory_order_relaxed),mem_rx_only_reset,mem_full_apb_restore_tx,mem_compact_restore_guard,mem_fixed_data_selected,restored,failed};}
esp_err_t last_error(){return state.error;}
std::int64_t last_elapsed_us(){return state.elapsed_us;}
bool last_transmit_done(){return state.done;}
std::uint8_t last_idle_value(){return state.idle;}
const char *stage(){return state.stage;}
const char *transport_name(){return "parlio_dma_tx";}
} // namespace dock_dma_tx
