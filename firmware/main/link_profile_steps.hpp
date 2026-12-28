#pragma once
// Where the time of one strip goes, from the end of the exchange before it to its own end: every microsecond belongs
// to exactly one step. Only the link task marks; the totals are read by the USB command (link, action steps).
#include <atomic>
#include <cstdint>
#ifdef ESP_PLATFORM
#include "esp_timer.h"
#include "esp_cpu.h"
#endif
namespace link_steps {
enum Step:unsigned {Between,Request,Pack,TxSetup,TxBus,TxWire,TxRelease,Ready,ReadyWake,RxSetup,Reply,ReplyWake,Tail,RxStop,Finish,count};
constexpr const char *names[count]={"between","request","pack","tx_setup","tx_bus","tx_wire","tx_release","ready","ready_wake","rx_setup","reply","reply_wake","tail","rx_stop","finish"};
struct Totals {std::uint64_t clocks[count]{},strips=0,list_bytes=0,codec_us=0,poll_clocks=0,polls=0,take_clocks=0,blocks=0,search_clocks=0,packed_ahead=0,reply_bytes=0,device_units=0;};
inline Totals totals;inline std::uint32_t last=0;inline bool running=false;inline std::atomic<bool> clear{true};
inline std::atomic<std::uint32_t> interrupted{0}; // when the READY interrupt came
inline std::uint32_t now() {
#ifdef ESP_PLATFORM
    return std::uint32_t(esp_timer_get_time()); // one clock for both cores: the READY interrupt may come on the other one
#else
    return 0;
#endif
}
// Adds the core's own clocks from here to the end of the scope. Only inside one task on one core.
struct Clocks {
    std::uint64_t &sum;std::uint32_t begun;
#ifdef ESP_PLATFORM
    explicit Clocks(std::uint64_t &to):sum(to),begun(esp_cpu_get_cycle_count()) {}
    ~Clocks() {sum+=std::uint32_t(esp_cpu_get_cycle_count()-begun);}
#else
    explicit Clocks(std::uint64_t &to):sum(to),begun(0) {}
#endif
};
inline void until(Step s,std::uint32_t at) {if(running)totals.clocks[s]+=std::uint32_t(at-last);last=at;}
inline void mark(Step s) {until(s,now());}
inline void begin() {if(clear.exchange(false)) {totals={};running=true;last=now();}else mark(Between);}
// A frame begins: the time since the frame before it belongs to no strip.
inline void resume() {last=now();}
}
