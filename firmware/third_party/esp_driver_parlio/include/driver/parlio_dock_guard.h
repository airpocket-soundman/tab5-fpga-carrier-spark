#pragma once
#include "esp_err.h"
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
// Callback-scoped proof held only during one synchronous driver callback.
// Never persist it or use it from ISR/another task. It authorizes no DMA start.
typedef struct parlio_dock_pair_guard {const void *scope;uint32_t generation;} parlio_dock_pair_guard_t;
typedef esp_err_t (*parlio_dock_guard_operation_t)(parlio_dock_pair_guard_t,void *);
#ifdef __cplusplus
}
#endif
