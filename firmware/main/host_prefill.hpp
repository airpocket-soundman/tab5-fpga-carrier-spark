#pragma once
#include <cstdint>
// Opt-in host buffer pre-fill omission for the FPGA render path (default OFF).
// The FPGA backend overwrites every colour pixel through the tile loop (known-clear
// fill or full tile/row readout) and never reads the depth buffer, so the full-frame
// zero fill is redundant on success. Omission is only trusted when the tile loop
// proves it covered every pixel (Coverage); otherwise the frame is reported failed.
namespace host_prefill {
// Colour and depth are both 16 bit per pixel.
constexpr std::uint64_t buffer_bytes(int width,int height) {return std::uint64_t(width)*std::uint64_t(height)*2u;}
constexpr std::uint64_t skipped_bytes(bool skip,int width,int height) {return skip?2u*buffer_bytes(width,height):0u;}
struct Coverage {
    std::uint64_t pixels=0;
    void add(unsigned width,unsigned height) {pixels+=std::uint64_t(width)*height;}
    constexpr bool complete(int width,int height) const {return pixels==std::uint64_t(width)*std::uint64_t(height);}
};
}
