#pragma once
#include "sdkconfig.h"
#include "fast_gpio_map.h"
#if defined(CONFIG_DOCK_EXPERIMENTAL_DIRECT_GPIO) && defined(CONFIG_IDF_TARGET_ESP32P4)
#include "hal/gpio_ll.h"
#include "esp_cpu.h"
#include "esp_private/esp_clk.h"
#include "esp_rom_sys.h"

// Experimental implementation tied to IDF5.5.2 ESP32-P4 GPIO registers.
// GPIO IO_MUX/drive/pulls are still configured by the existing reviewed path.
// No interrupt masking: scheduling can lengthen a pulse; the 100ms link timeout
// remains active. Main task must remain pinned to its configured CPU core.
typedef struct {
    uint32_t intervals,min_cycles,max_cycles;
    uint64_t total_cycles;
} fast_gpio_period_stats;
static fast_gpio_bits fast_gpio_lut[256];
static fast_gpio_timing fast_gpio_ns={100000,100000,200000};
static uint32_t fast_gpio_cpu_hz,fast_gpio_half_cycles,fast_gpio_setup_cycles,fast_gpio_guard_cycles;
static fast_gpio_period_stats fast_gpio_periods[2];
static unsigned fast_gpio_direction;
static bool fast_gpio_extrema_available=true;
static bool fast_gpio_previous_valid;
static uint32_t fast_gpio_previous_rise;

static inline void fast_gpio_fence(void) { __asm__ __volatile__("fence iorw,iorw" ::: "memory"); }
static inline void fast_gpio_wait(uint32_t ns,uint32_t cycles) {
    if(ns>=1000 && ns%1000==0) { esp_rom_delay_us(ns/1000);return; }
    const uint32_t start=esp_cpu_get_cycle_count();
    while((uint32_t)(esp_cpu_get_cycle_count()-start)<cycles) { __asm__ __volatile__("" ::: "memory"); }
}
static inline void fast_gpio_reset_stats(void) {
    memset(fast_gpio_periods,0,sizeof(fast_gpio_periods));fast_gpio_previous_valid=false;fast_gpio_extrema_available=true;
}
static inline void fast_gpio_stream(bool read) {
    fast_gpio_direction=read?1:0;fast_gpio_previous_valid=false;
}
static inline void fast_gpio_initialize(fast_gpio_timing timing) {
    fast_gpio_ns=timing;fast_gpio_cpu_hz=(uint32_t)esp_clk_cpu_freq();
    fast_gpio_half_cycles=fast_gpio_ns_cycles(timing.half_ns,fast_gpio_cpu_hz);
    fast_gpio_setup_cycles=fast_gpio_ns_cycles(timing.setup_ns,fast_gpio_cpu_hz);
    fast_gpio_guard_cycles=fast_gpio_ns_cycles(timing.guard_ns,fast_gpio_cpu_hz);
    for(unsigned i=0;i<256;i++) fast_gpio_lut[i]=fast_gpio_encode((uint8_t)i);
    fast_gpio_reset_stats();
}
static inline void fast_gpio_data_input(void) {
    GPIO.enable_w1tc.val=FAST_GPIO_DATA_LOW_MASK;
    GPIO.enable1_w1tc.val=FAST_GPIO_DATA_HIGH_MASK;
    fast_gpio_fence();
}
static inline void fast_gpio_data_output(void) {
    GPIO.enable_w1ts.val=FAST_GPIO_DATA_LOW_MASK;
    GPIO.enable1_w1ts.val=FAST_GPIO_DATA_HIGH_MASK;
    fast_gpio_fence();
}
static inline void fast_gpio_write_data(uint8_t value) {
    const fast_gpio_bits bits=fast_gpio_lut[value];
    GPIO.out_w1tc.val=FAST_GPIO_DATA_LOW_MASK^bits.low;
    GPIO.out1_w1tc.val=FAST_GPIO_DATA_HIGH_MASK^bits.high;
    GPIO.out_w1ts.val=bits.low;GPIO.out1_w1ts.val=bits.high;
    fast_gpio_fence();
}
static inline uint8_t fast_gpio_read_data(void) {
    const uint32_t low=GPIO.in.in_data_next,high=GPIO.in1.in1_data_next;
    return fast_gpio_decode(low,high);
}
static inline void fast_gpio_clock(unsigned high) {
    gpio_ll_set_level(&GPIO,16,high);fast_gpio_fence();
}
static inline void fast_gpio_dir(unsigned high) {
    gpio_ll_set_level(&GPIO,51,high);fast_gpio_fence();
}
static inline unsigned fast_gpio_ready(void) { return (unsigned)gpio_ll_get_level(&GPIO,45); }
static inline void fast_gpio_pulse(void) {
    fast_gpio_clock(1);
    const uint32_t rise=esp_cpu_get_cycle_count();
    if(fast_gpio_previous_valid) {
        const uint32_t period=rise-fast_gpio_previous_rise;
        fast_gpio_period_stats *stats=&fast_gpio_periods[fast_gpio_direction];
        if(!stats->intervals || period<stats->min_cycles) stats->min_cycles=period;
        if(period>stats->max_cycles) stats->max_cycles=period;
        stats->intervals++;stats->total_cycles+=period;
    }
    fast_gpio_previous_rise=rise;fast_gpio_previous_valid=true;
    // Telemetry overhead can only lengthen HIGH. Actual CPU-observed periods
    // include that overhead; no requested-frequency performance claim is made.
    fast_gpio_wait(fast_gpio_ns.half_ns,fast_gpio_half_cycles);
    fast_gpio_clock(0);fast_gpio_wait(fast_gpio_ns.half_ns,fast_gpio_half_cycles);
}
static inline void fast_gpio_setup_wait(void) { fast_gpio_wait(fast_gpio_ns.setup_ns,fast_gpio_setup_cycles); }
static inline void fast_gpio_guard_wait(void) { fast_gpio_wait(fast_gpio_ns.guard_ns,fast_gpio_guard_cycles); }

// Burst transport: constant mode inside the byte loop, cached fixed-clock
// cycle delays, and first/last-edge averages only. No per-byte 64-bit counter
// update or min/max scan. The extrema are explicitly unavailable for this path.
static inline __attribute__((always_inline)) void fast_gpio_wait_cycles(uint32_t cycles) {
    const uint32_t start=esp_cpu_get_cycle_count();
    while((uint32_t)(esp_cpu_get_cycle_count()-start)<cycles) { __asm__ __volatile__("" ::: "memory"); }
}
static inline void fast_gpio_record_burst(unsigned direction,unsigned bytes,uint32_t first,uint32_t last) {
    fast_gpio_extrema_available=false;
    fast_gpio_previous_valid=false;
    if(bytes<2) return;
    fast_gpio_period_stats *stats=&fast_gpio_periods[direction];
    stats->intervals+=bytes-1;stats->total_cycles+=(uint32_t)(last-first);
    stats->min_cycles=0;stats->max_cycles=0;
}
static inline bool fast_gpio_read_burst(uint8_t *data,unsigned bytes) {
    uint32_t first=0,last=0;
    for(unsigned i=0;i<bytes;++i) {
        if(!fast_gpio_ready()) return false;
        fast_gpio_wait_cycles(fast_gpio_setup_cycles);
        const uint8_t value=fast_gpio_read_data();
        fast_gpio_clock(1);
        if(i==0) first=esp_cpu_get_cycle_count();
        if(i+1==bytes) last=esp_cpu_get_cycle_count();
        fast_gpio_wait_cycles(fast_gpio_half_cycles);
        fast_gpio_clock(0);fast_gpio_wait_cycles(fast_gpio_half_cycles);
        data[i]=value;
    }
    fast_gpio_record_burst(1,bytes,first,last);return true;
}
static inline void fast_gpio_write_burst(const uint8_t *data,unsigned bytes) {
    uint32_t first=0,last=0;
    for(unsigned i=0;i<bytes;++i) {
        fast_gpio_write_data(data[i]);fast_gpio_wait_cycles(fast_gpio_setup_cycles);
        fast_gpio_clock(1);
        if(i==0) first=esp_cpu_get_cycle_count();
        if(i+1==bytes) last=esp_cpu_get_cycle_count();
        fast_gpio_wait_cycles(fast_gpio_half_cycles);
        fast_gpio_clock(0);fast_gpio_wait_cycles(fast_gpio_half_cycles);
    }
    fast_gpio_record_burst(0,bytes,first,last);
}
#endif
