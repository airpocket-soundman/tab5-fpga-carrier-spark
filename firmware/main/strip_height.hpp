#pragma once
// Rows of a strip: 32 or 16, a property of the circuit. dock_gpu.cpp sets it when the link is
// armed; it stays the same for a whole picture. Lists made for the other height are of no use.
#include "lab.hpp"
#include <atomic>
namespace lab::strip {
inline std::atomic<unsigned> row_shift{5};
inline unsigned shift_now() {return row_shift.load(std::memory_order_relaxed);}
constexpr unsigned most_strips=(height+15)/16;
constexpr unsigned count_of(unsigned shift,unsigned lines=height) {return (lines+(1u<<shift)-1)>>shift;}
}
