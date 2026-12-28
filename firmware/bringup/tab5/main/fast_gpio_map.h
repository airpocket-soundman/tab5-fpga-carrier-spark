#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <ctype.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>

// Fixed reviewed Dock bus only: D0..7=18,19,5,3,4,2,48,47.
#define FAST_GPIO_DATA_LOW_MASK ((1u<<18)|(1u<<19)|(1u<<5)|(1u<<3)|(1u<<4)|(1u<<2))
#define FAST_GPIO_DATA_HIGH_MASK ((1u<<16)|(1u<<15))
typedef struct { uint32_t low, high; } fast_gpio_bits;
typedef struct { uint32_t half_ns, setup_ns, guard_ns; } fast_gpio_timing;
static inline fast_gpio_bits fast_gpio_encode(uint8_t byte) {
    fast_gpio_bits bits={
        ((uint32_t)(byte&1)<<18)|((uint32_t)(byte&2)<<18)|
        ((uint32_t)(byte&4)<<3)|((uint32_t)(byte&8))|
        ((uint32_t)(byte&16))|((uint32_t)(byte&32)>>3),
        ((uint32_t)(byte&64)<<10)|((uint32_t)(byte&128)<<8)};
    return bits;
}
static inline uint8_t fast_gpio_decode(uint32_t low,uint32_t high) {
    return (uint8_t)(((low>>18)&1)|((low>>18)&2)|((low>>3)&4)|
        (low&8)|(low&16)|((low<<3)&32)|((high>>10)&64)|((high>>8)&128));
}
static inline bool fast_gpio_timing_parse(const char *line,fast_gpio_timing *out) {
    if(strncmp(line,"timing-ns ",10)) return false;
    const char *p=line+10; unsigned long value[3];
    for(unsigned i=0;i<3;i++) {
        while(isspace((unsigned char)*p)) p++;
        if(!isdigit((unsigned char)*p)) return false;
        errno=0; char *end;value[i]=strtoul(p,&end,10);
        if(errno || (i<2 && !isspace((unsigned char)*end))) return false;
        p=end;
    }
    while(isspace((unsigned char)*p)) p++;
    if(*p || value[0]<10 || value[0]>1000000 || value[1]<10 || value[1]>1000000 ||
       value[2]<200 || value[2]>1000000) return false;
    *out=(fast_gpio_timing){(uint32_t)value[0],(uint32_t)value[1],(uint32_t)value[2]};
    return true;
}
static inline uint32_t fast_gpio_ns_cycles(uint32_t ns,uint32_t cpu_hz) {
    return (uint32_t)(((uint64_t)ns*cpu_hz+999999999u)/1000000000u);
}
