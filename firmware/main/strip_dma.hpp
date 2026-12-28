#pragma once
// ESP32-P4 engine for strip_band.hpp: memory-to-memory GDMA from two internal bands to the
// picture in PSRAM. Included by dock_dma_rx.cpp only; one owner task.
//
// Written against IDF 5.5.2 (async_memcpy_gdma.c is the model). esp_async_memcpy itself
// allocates two link lists, a stash buffer and an interrupt for every copy; here the lists
// are made once and the end is polled, as the receiver on this core polls its own DMA.
#include "strip_band.hpp"
#include "bus_turns.hpp"
#include "cpu_overlay.hpp"
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "hal/ahb_dma_ll.h"
#include "hal/axi_dma_ll.h"
#include "hal/gdma_ll.h"
#include "sdkconfig.h"
#include "soc/ext_mem_defs.h"
#include "soc/soc_caps.h"
#include "esp_private/gdma.h"
#include "esp_private/gdma_link.h"

#if !SOC_AXI_GDMA_SUPPORT_PSRAM || !SOC_AHB_GDMA_SUPPORT_PSRAM
#error "Strip bands need a GDMA that writes PSRAM"
#endif
static_assert(strip_band::line_bytes==CONFIG_CACHE_L2_CACHE_LINE_SIZE && strip_band::line_bytes==CONFIG_CACHE_L1_CACHE_LINE_SIZE,
              "The picture and the bands are synchronised in whole cache lines");

namespace strip_dma {
// The receiver's own DMA is on the AXI controller. The AHB one is slower but separate.
enum class Bus:std::uint8_t {Axi,Ahb};
// Measuring only (link action band_check): does memory hold what the CPU wrote once the write-back
// has returned? The lists to the FPGA now and then missed one line (docs/exchange-breakdown.md).
struct BandCheck {
    std::atomic<bool> on{false};
    std::atomic<std::uint32_t> bands{0},stale{0},late{0},healed{0},stuck{0}; // lines, but for bands
    static bool same(const std::uint8_t *line) {
        const auto *seen=reinterpret_cast<const std::uint32_t *>(line);
        const auto *memory=reinterpret_cast<const volatile std::uint32_t *>(reinterpret_cast<std::uintptr_t>(line)+SOC_NON_CACHEABLE_OFFSET);
        for(unsigned i=0;i<strip_band::line_bytes/4;++i)if(seen[i]!=memory[i])return false;
        return true;
    }
    template<class Sync> void look(std::uint8_t *at,std::size_t n,Sync &&again) {
        bands.fetch_add(1);
        for(std::size_t i=0;i+strip_band::line_bytes<=n;i+=strip_band::line_bytes)if(!same(at+i)) {
            stale.fetch_add(1);
            const auto begun=esp_timer_get_time();while(esp_timer_get_time()-begun<20) {}
            if(same(at+i))late.fetch_add(1);
            else {(void)again(at+i,strip_band::line_bytes);(same(at+i)?healed:stuck).fetch_add(1);}
        }
    }
};
inline BandCheck band_check;
class Engine {
    static constexpr std::size_t burst=64;          // one cache line
    static constexpr std::int64_t limit_us=20000;   // 5 KB; ordinary copies are far below 1 ms, but up to 4.9 ms were seen (the task was away)
    // A list for each band. The DMA writes the last item back (owner: CPU) a little after it has
    // reported the end: with one list for both bands that write now and then hit the item of the
    // next copy, which then stopped with a descriptor error after its first 4032 bytes.
    struct Channel {
        gdma_channel_handle_t tx=nullptr,rx=nullptr;gdma_link_list_handle_t from[strip_band::count]{},to[strip_band::count]{};int id=-1;
    } channels[2];
    Channel *active=nullptr;Bus bus=Bus::Axi;
    std::uint8_t *bands[strip_band::count]{},*picture=nullptr;
    bool running=false;std::int64_t begun=0;
    const char *problem_="none";
    portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;

    bool refuse(const char *why) {problem_=why;return false;}
    void clear_end() {
        if(bus==Bus::Axi)axi_dma_ll_rx_clear_interrupt_status(AXI_DMA_LL_GET_HW(0),active->id,UINT32_MAX);
        else ahb_dma_ll_rx_clear_interrupt_status(AHB_DMA_LL_GET_HW(0),active->id,UINT32_MAX);
    }
    std::uint32_t events() const {
        return bus==Bus::Axi?axi_dma_ll_rx_get_interrupt_status(AXI_DMA_LL_GET_HW(0),active->id,true):
                             ahb_dma_ll_rx_get_interrupt_status(AHB_DMA_LL_GET_HW(0),active->id,true);
    }
    static void close(Channel &c) {
        for(auto *lists:{c.from,c.to})for(unsigned i=0;i<strip_band::count;++i)if(lists[i])gdma_del_link_list(lists[i]);
        for(auto *h:{&c.rx,&c.tx})if(*h) {(void)gdma_disconnect(*h);(void)gdma_del_channel(*h);}
        c=Channel{};
    }
    static bool open(Channel &c,Bus which) {
        if(c.id>=0)return true;
        const auto create=which==Bus::Axi?gdma_new_axi_channel:gdma_new_ahb_channel;
        gdma_channel_alloc_config_t alloc{};alloc.direction=GDMA_CHANNEL_DIRECTION_TX;alloc.flags.reserve_sibling=1;
        bool ok=create(&alloc,&c.tx)==ESP_OK;
        if(ok) {alloc={};alloc.direction=GDMA_CHANNEL_DIRECTION_RX;alloc.sibling_chan=c.tx;ok=create(&alloc,&c.rx)==ESP_OK;}
        std::uint32_t free_ids=0;
        ok=ok && gdma_get_free_m2m_trig_id_mask(c.tx,&free_ids)==ESP_OK && free_ids;
        if(ok) {
            gdma_trigger_t trigger{};trigger.periph=GDMA_TRIG_PERIPH_M2M;trigger.instance_id=__builtin_ctz(free_ids);trigger.bus_id=SOC_GDMA_TRIG_PERIPH_M2M0_BUS;
            ok=gdma_connect(c.rx,trigger)==ESP_OK && gdma_connect(c.tx,trigger)==ESP_OK;
        }
        gdma_strategy_config_t strategy{};strategy.owner_check=true;strategy.auto_update_desc=true;strategy.eof_till_data_popped=true;
        gdma_transfer_config_t transfer{};transfer.max_data_burst_size=burst;transfer.access_ext_mem=true;
        gdma_link_list_config_t list{};list.num_items=strip_band::band_bytes/4032+1;list.item_alignment=GDMA_LL_AXI_DESC_ALIGNMENT;
        for(auto *h:{&c.tx,&c.rx})ok=ok && gdma_apply_strategy(*h,&strategy)==ESP_OK && gdma_config_transfer(*h,&transfer)==ESP_OK;
        for(unsigned i=0;i<strip_band::count;++i)ok=ok && gdma_new_link_list(&list,&c.from[i])==ESP_OK && gdma_new_link_list(&list,&c.to[i])==ESP_OK;
        std::size_t internal=0,external=0;
        ok=ok && gdma_get_alignment_constraints(c.rx,&internal,&external)==ESP_OK && external<=strip_band::line_bytes;
        int id=-1;ok=ok && gdma_get_group_channel_id(c.rx,nullptr,&id)==ESP_OK;
        if(!ok) {close(c);return false;}
        c.id=id;return true;
    }
    static bool mount(gdma_link_list_handle_t list,void *at,std::size_t n) {
        gdma_buffer_mount_config_t m{};m.buffer=at;m.buffer_alignment=strip_band::line_bytes;m.length=n;m.flags.mark_eof=true;m.flags.mark_final=true;
        return gdma_link_mount_buffers(list,0,&m,1,nullptr)==ESP_OK;
    }
    // In a critical section esp_cache_msync skips its mutex, which the PPA driver holds on the
    // other core while it goes through a whole picture. The receiver syncs its blocks this way too.
    bool sync(void *at,std::size_t n,int flags) {
        portENTER_CRITICAL(&lock);const auto result=esp_cache_msync(at,n,flags);portEXIT_CRITICAL(&lock);
        return result==ESP_OK;
    }
public:
    const char *problem() const {return problem_;}
    // From the link task, around every transfer: no copy runs in between. held: how long copies waited (us).
    bus_turns::Turns turns;std::atomic<bool> turns_on{true};std::atomic<std::uint32_t> held{0};
    void link_begin() {
        const auto asked=esp_timer_get_time();
        (void)turns.link_begin([&]{return (events()&GDMA_LL_EVENT_RX_SUC_EOF)!=0;},[&]{return esp_timer_get_time()-asked>limit_us;});
    }
    void link_end() {turns.link_end();}
    std::size_t internal_bytes() const {std::size_t n=0;for(const auto *b:bands)if(b)n+=strip_band::band_bytes+strip_band::slack;return n;}
    // Before a strip, while the link clock stands. False: this strip goes the CPU way.
    bool prepare(void *out,std::size_t length,Bus wanted) {
        if(running)return refuse("busy");
        if(!esp_ptr_external_ram(out) || !strip_band::aligned(out,length))return refuse("picture_not_aligned");
        for(auto &b:bands)if(!b) {
            constexpr auto size=strip_band::band_bytes+strip_band::slack;
            b=static_cast<std::uint8_t *>(heap_caps_aligned_alloc(strip_band::line_bytes,size,MALLOC_CAP_INTERNAL|MALLOC_CAP_DMA|MALLOC_CAP_8BIT));
            if(!b) {for(auto &other:bands) {heap_caps_free(other);other=nullptr;}return refuse("no_internal_memory");}
        }
        auto &c=channels[unsigned(wanted)];
        if(!open(c,wanted))return refuse("no_dma_channel");
        active=&c;bus=wanted;picture=static_cast<std::uint8_t *>(out);
        // Old lines of this strip must not be written back over the new pixels.
        if(!sync(out,length,ESP_CACHE_MSYNC_FLAG_DIR_M2C))return refuse("cache_sync_failed");
        problem_="none";return true;
    }
    // Only while no copy runs. The next prepare() takes them again.
    void give_back() {if(!running)for(auto &b:bands) {heap_caps_free(b);b=nullptr;}}
    // After the last copy: whatever the CPU loaded meanwhile is old.
    bool settle(std::size_t length) {return sync(picture,length,ESP_CACHE_MSYNC_FLAG_DIR_M2C) || refuse("cache_sync_failed");}

    std::uint32_t clock() const {return esp_cpu_get_cycle_count();}
    std::uint8_t *band(unsigned i) {return bands[i];}
    bool start(unsigned i,std::size_t at,std::size_t n) {
        cpu_overlay::early.lay(reinterpret_cast<std::uint16_t *>(bands[i]),picture+at,n);
        if(!mount(active->from[i],bands[i],n) || !mount(active->to[i],picture+at,n))return refuse("mount_failed");
        if(!sync(bands[i],n,ESP_CACHE_MSYNC_FLAG_DIR_C2M))return refuse("cache_sync_failed");
        if(band_check.on.load(std::memory_order_relaxed))band_check.look(bands[i],n,[&](void *at,std::size_t bytes){return sync(at,bytes,ESP_CACHE_MSYNC_FLAG_DIR_C2M);});
        clear_end(); // before the turn: the link looks at the end event of this copy
        const auto asked=esp_timer_get_time();
        if(turns_on.load() && !turns.copy_begin([&]{return esp_timer_get_time()-asked>limit_us;}))return refuse("link_kept_the_bus");
        held.fetch_add(std::uint32_t(esp_timer_get_time()-asked));
        __asm__ __volatile__("fence iorw,iorw":::"memory");
        begun=esp_timer_get_time();running=true;
        if(gdma_start(active->rx,gdma_link_get_head_addr(active->to[i]))==ESP_OK && gdma_start(active->tx,gdma_link_get_head_addr(active->from[i]))==ESP_OK)return true;
        abort();return refuse("start_failed");
    }
    bool busy() {
        if(!running)return false;
        // The same event that ends a copy in esp_async_memcpy, read without the interrupt.
        if(events()&GDMA_LL_EVENT_RX_SUC_EOF) {running=false;turns.copy_end();}
        return running;
    }
    bool late() const {return esp_timer_get_time()-begun>limit_us;}
    void abort() {
        (void)gdma_stop(active->tx);(void)gdma_stop(active->rx);(void)gdma_reset(active->tx);(void)gdma_reset(active->rx);
        clear_end();running=false;turns.copy_end();problem_="copy_timeout";
    }
};
}
