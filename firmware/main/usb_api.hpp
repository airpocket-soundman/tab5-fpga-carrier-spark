#pragma once
#include "cJSON.h"
namespace usb_api {
using Handler = cJSON *(*)(const cJSON *request);
void start(Handler handler);
cJSON *success(cJSON *data);
cJSON *error(const char *code, const char *message);
}
