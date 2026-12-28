/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
static inline bool parlio_dock_phase_matches(bool positive,uint32_t input,uint32_t output){return input==(uint32_t)positive && output==(uint32_t)positive;}
