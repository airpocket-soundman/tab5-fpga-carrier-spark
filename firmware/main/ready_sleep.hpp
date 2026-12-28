#pragma once
// Waits for a level of the FPGA's READY pin without watching it: the task sleeps, and an
// interrupt wakes it. One task at a time (the link task).
#include <cstdint>
namespace ready_sleep {
void select(bool on);           // off: wait() returns at once and the caller watches the pin
bool selected();
// Returns when READY has the level, at the time given (esp_timer), or at once when off.
void wait(int level,std::int64_t until);
std::uint32_t waits();          // how often the task really slept
}
