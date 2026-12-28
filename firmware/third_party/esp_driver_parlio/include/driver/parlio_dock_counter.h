// Project-local task-side extension; sample at least once per bounded packet.
#pragma once
#include <stdint.h>
static inline uint64_t parlio_dock_extend_counter(uint64_t total,uint32_t previous,uint32_t now) {
    return total+(uint32_t)(now-previous);
}
