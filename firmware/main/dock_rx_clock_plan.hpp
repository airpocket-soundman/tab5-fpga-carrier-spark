#pragma once
#include <cstdint>

// Pure metadata: no peripheral, GPIO or allocator access.
namespace dock_dma_clock {
struct Plan {
    std::uint32_t requested_hz=0,source_hz=0;
    std::uint32_t integer=0,numerator=0,denominator=0,sdk_actual_hz=0;
    std::uint64_t exact_hz_numerator=0,exact_hz_denominator=0;
    bool driver_verified=false,restore_verified=false;
    bool valid() const { return sdk_actual_hz!=0; }
    bool fractional() const { return numerator!=0; }
};
// Explicit MEM finite-RX experiments. Values are integer-Hz floor labels for PLL160M / integer.
constexpr std::uint32_t mem_experimental_divider(std::uint32_t hz){return hz==17777777?9:hz==26666666?6:hz==32000000?5:hz==40000000?4:0;}
bool supported(std::uint32_t requested_hz);
// Calls the same official HAL calculator as IDF5.5.2 PARLIO RX configuration.
// source_hz is supplied by the driver's clock-tree query, not assumed measured.
Plan calculate(std::uint32_t requested_hz,std::uint32_t source_hz);
inline bool same_divider(const Plan &p,std::uint32_t integer,std::uint32_t numerator,std::uint32_t denominator) {
    return p.valid() && p.integer==integer && p.numerator==numerator && p.denominator==denominator;
}
}
