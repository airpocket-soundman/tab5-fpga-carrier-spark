#pragma once
#include <cstddef>
#include <cstdint>
// Opt-in DMA receive optimizations. Everything defaults to the physically
// validated conservative behavior; no option changes failure handling.
namespace dma_optimize {
// success_snapshot: copy the received window into the diagnostic snapshot even
//   when the response was accepted. false skips that copy on success only;
//   failures always keep the snapshot and failed-window copies.
// zero_copy_view: tile readout decodes directly from the validated body held in
//   the stream window instead of first copying it to a staging buffer. The view
//   is valid until the next read, configure or shutdown.
// spin_budget_us: finite short-response only. Spin at most this long on an
//   acquire flag set by the receive-done callback (IRQs stay enabled), then
//   always call the public wait_all_done for the remaining deadline.
// reuse_stream_crc: continuous-stream tile readout only. The stream parser has
//   already verified the complete 2058-byte body (header and payload CRC) over
//   the exact bytes handed to the caller, so the caller re-checks only the
//   header instead of repeating the 2048-byte payload CRC. Failures and every
//   other path keep the full validation.
struct Options {
    bool success_snapshot=true;
    bool zero_copy_view=false;
    std::uint32_t spin_budget_us=0;
    bool reuse_stream_crc=false;
};
inline constexpr std::uint32_t max_spin_budget_us=1000;
constexpr bool valid(const Options &o) {return o.spin_budget_us<=max_spin_budget_us;}
// Snapshot copy policy: failures always keep it.
constexpr bool keep_snapshot(bool response_ok,const Options &o) {return !response_ok || o.success_snapshot;}

struct SpinResult {
    bool attempted=false,hit=false,exceeded=false;
    std::uint64_t elapsed_us=0;
};
// done(): acquire-load of the completion flag. now_us(): monotonic microseconds.
// Never blocks; returns after the flag is seen or the budget has elapsed.
template<class Done,class Now>
SpinResult bounded_spin(Done done,Now now_us,std::uint32_t budget_us) {
    SpinResult r;
    if(!budget_us) return r;
    r.attempted=true;
    const auto begin=static_cast<std::int64_t>(now_us());
    for(;;) {
        if(done()) {r.hit=true;break;}
        const auto elapsed=static_cast<std::int64_t>(now_us())-begin;
        if(elapsed>=static_cast<std::int64_t>(budget_us)) {r.exceeded=true;break;}
    }
    const auto total=static_cast<std::int64_t>(now_us())-begin;
    r.elapsed_us=total>0?static_cast<std::uint64_t>(total):0;
    return r;
}
}
