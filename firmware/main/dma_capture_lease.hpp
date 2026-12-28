#pragma once
#include "dma_stream_profile.hpp"
#include <cstdint>
namespace dma_stream {
inline constexpr std::uint32_t capture_budget=lease_bytes,late_reserve=reserve_bytes;
enum class LeaseDecision {Continue,LatchReady,StopReadyTail,StopBudget};
// Default retains the legacy helper contract. Live capture must pass the
// task-published full-body CRC candidate explicitly; READY alone is not proof
// that DMA has published the response (an unfinished old descriptor may lead it).
inline LeaseDecision lease_decision(std::uint32_t epoch_bytes,bool ready_latched,bool ready_low,bool crc_candidate=true) {
    if(epoch_bytes>=capture_budget)return LeaseDecision::StopBudget;
    if(ready_latched)return crc_candidate?LeaseDecision::StopReadyTail:LeaseDecision::Continue;
    return ready_low?LeaseDecision::LatchReady:LeaseDecision::Continue;
}
inline bool body_within_lease(std::uint64_t begin,std::uint64_t end) {
    return end>=begin && end-begin<=capture_budget;
}
}
