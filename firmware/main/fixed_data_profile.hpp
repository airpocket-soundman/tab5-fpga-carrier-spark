#pragma once
#include <cstdint>
namespace fixed_data_profile {
constexpr unsigned pins[8]={18,19,5,3,4,2,48,47};
constexpr std::uint32_t low_mask=(1u<<18)|(1u<<19)|(1u<<5)|(1u<<3)|(1u<<4)|(1u<<2),high_mask=(1u<<16)|(1u<<15);
constexpr std::uint32_t matrix(unsigned signal){return signal|(1u<<10);}
constexpr bool valid(std::uint32_t actual,unsigned signal){return signal<=256 && actual==matrix(signal);}
constexpr bool oe(std::uint32_t low,std::uint32_t high,bool enabled){return (low&low_mask)==(enabled?low_mask:0) && (high&high_mask)==(enabled?high_mask:0);}
static_assert(!(low_mask&(1u<<16)) && !(high_mask&((1u<<19)|(1u<<13))),"DATA masks overlap CLK/DIR/READY");
}
