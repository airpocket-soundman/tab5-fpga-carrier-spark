#pragma once
#include "dock_rx_clock_plan.hpp"
#include "hal/hal_utils.h"

namespace dock_dma_clock {
// Reuse the full calculated divider after APB reset. Do not reconstruct only
// its integer part from requested/rounded Hz: fractional state would be lost.
inline hal_utils_clk_div_t restore_divider(const Plan &plan) {
    hal_utils_clk_div_t result{};
    result.integer=plan.integer;
    result.denominator=plan.denominator;
    result.numerator=plan.numerator;
    return result;
}
}
