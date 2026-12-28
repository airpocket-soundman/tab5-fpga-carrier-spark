#pragma once
#include "cJSON.h"
#include <cstdint>
#include <cstdio>
namespace last_reset {
void load();         // once, at the start of app_main
void add(cJSON *d);  // reset_reason, and last_panic after a crash
}
