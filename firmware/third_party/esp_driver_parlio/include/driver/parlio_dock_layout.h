/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <stddef.h>
#include <stdbool.h>
/* Project opt-in only: the baseline zero pair preserves upstream layout. */
static inline bool parlio_dock_layout_valid(size_t block,size_t nodes,size_t maximum) {
    return (!block && !nodes) || (((block==1024 && (nodes==4 || nodes==8 || nodes==32)) || (block==2048 && (nodes==16 || nodes==32))) && maximum==block*nodes);
}
static inline size_t parlio_dock_layout_count(size_t block,size_t nodes,size_t total) {
    return block && nodes && total==block*nodes ? nodes:0;
}
