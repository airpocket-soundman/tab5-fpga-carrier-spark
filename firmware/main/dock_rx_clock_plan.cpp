#include "dock_rx_clock_plan_sdk.hpp"
#include <numeric>
#include "dma_stream_profile.hpp"

namespace dock_dma_clock {
// Finite-RX only, explicit opt-in (CONFIG_DOCK_RX_FINE_CLOCKS, default off).
// Fractional-divider points between the profile rates; continuous RX remains
// limited by dma_stream::continuous_rate(). Experimental, not waveform-verified.
#if defined(CONFIG_DOCK_RX_FINE_CLOCKS) || defined(DOCK_RX_FINE_CLOCKS_TEST)
constexpr bool fine_point(std::uint32_t hz) {
    return hz==11000000 || hz==12000000 || hz==12307692 || hz==12500000 ||
           hz==13333333 || hz==14000000 || hz==14545455 || hz==15000000;
}
#else
constexpr bool fine_point(std::uint32_t) {return false;}
#endif
bool supported(std::uint32_t requested) {
#ifdef CONFIG_DOCK_MEM_PROBE_DMA
    // MEM uses finite capture, independent of the GFX continuous descriptor profile.
    if(requested==8000000||requested==10000000||requested==16000000||requested==20000000||mem_experimental_divider(requested)!=0)return true;
#endif
    return requested==500000 || dma_stream::continuous_rate(requested) || fine_point(requested);
}
Plan calculate(std::uint32_t requested,std::uint32_t source) {
    if(!supported(requested) || !source) return {};
    hal_utils_clk_info_t info{};
    info.src_freq_hz=source;info.exp_freq_hz=requested;
    // P4 PARLIO_LL_RX_MAX_CLK_{INT,FRACT}_DIV=0x100. Same exclusive bounds
    // and accurate calculator as the pinned driver's set-clock routine.
    info.max_integ=0x100;info.min_integ=1;info.max_fract=0x100;
    hal_utils_clk_div_t divider{};
    const auto actual=hal_utils_calc_clk_div_frac_accurate(&info,&divider);
    if(!actual) return {};
#ifdef CONFIG_DOCK_MEM_PROBE_DMA
    // Never silently substitute a fractional point for an explicit MEM integer-divider experiment.
    const auto required=mem_experimental_divider(requested);
    if(required && (source!=160000000 || divider.integer!=required || divider.numerator!=0 || actual!=requested))return {};
#endif
    Plan plan;
    plan.requested_hz=requested;plan.source_hz=source;
    plan.integer=divider.integer;plan.numerator=divider.numerator;
    plan.denominator=divider.denominator;plan.sdk_actual_hz=actual;
    const std::uint64_t numerator=std::uint64_t(source)*divider.denominator;
    const std::uint64_t denominator=std::uint64_t(divider.integer)*divider.denominator+divider.numerator;
    const auto divisor=std::gcd(numerator,denominator);
    plan.exact_hz_numerator=numerator/divisor;plan.exact_hz_denominator=denominator/divisor;
    return plan;
}
}
