#include "usb_api.hpp"
#include "sdkconfig.h"
#include "driver/usb_serial_jtag.h"
#include "esp_check.h"
#include "freertos/task.h"
#include <cmath>
#include <algorithm>
#include <cstdlib>
#include <cstring>

namespace usb_api {
namespace {
Handler dispatch;
bool send(const char *data,size_t size) {
    while(size) {
        int n=usb_serial_jtag_write_bytes(data,std::min(size,size_t(1024)),pdMS_TO_TICKS(2000));
        if(n<=0) return false;
        data+=n; size-=n;
    }
    return true;
}
void reply(cJSON *root,const cJSON *id) {
    if(!root) root=error("no_memory","Response allocation failed");
    if(!root) return;
    cJSON_AddNumberToObject(root,"v",1);
    if(id) cJSON_AddItemToObject(root,"id",cJSON_Duplicate(id,false));
    else cJSON_AddNullToObject(root,"id");
    char *text=cJSON_PrintUnformatted(root);
    if(text) { send(text,std::strlen(text)); send("\n",1); cJSON_free(text); }
    cJSON_Delete(root);
}
void process(char *line) {
    cJSON *req=cJSON_ParseWithOpts(line,nullptr,true);
    const cJSON *id=cJSON_GetObjectItemCaseSensitive(req,"id");
    const cJSON *v=cJSON_GetObjectItemCaseSensitive(req,"v");
    const cJSON *cmd=cJSON_GetObjectItemCaseSensitive(req,"cmd");
    bool valid_id=cJSON_IsNumber(id) && id->valuedouble>=0 && id->valuedouble<=2147483647 && std::floor(id->valuedouble)==id->valuedouble;
    if(!cJSON_IsObject(req) || !valid_id || !cJSON_IsNumber(v) || v->valuedouble!=1 || !cJSON_IsString(cmd))
        reply(error("bad_request","Require JSON object: v=1, integer id, string cmd"),valid_id?id:nullptr);
    else reply(dispatch(req),id);
    cJSON_Delete(req);
}
void task(void *) {
    char line[1025]; size_t used=0; bool overflow=false;
    for(;;) {
        char bytes[128]; int n=usb_serial_jtag_read_bytes(bytes,sizeof bytes,pdMS_TO_TICKS(100));
        for(int i=0;i<n;++i) {
            char c=bytes[i];
            if(c=='\n') {
                if(overflow) reply(error("too_long","Maximum request is 1024 bytes"),nullptr);
                else if(used) { line[used]=0; process(line); }
                used=0; overflow=false;
            } else if(c!='\r') {
                if(c==0) overflow=true;
                if(used<1024 && !overflow) line[used++]=c; else overflow=true;
            }
        }
    }
}
}
cJSON *success(cJSON *data) {
    auto *root=cJSON_CreateObject(); cJSON_AddBoolToObject(root,"ok",true);
    cJSON_AddItemToObject(root,"data",data); return root;
}
cJSON *error(const char *code,const char *message) {
    auto *root=cJSON_CreateObject(); cJSON_AddBoolToObject(root,"ok",false);
    cJSON_AddStringToObject(root,"error",code); cJSON_AddStringToObject(root,"message",message); return root;
}
void start(Handler handler) {
    dispatch=handler;
    usb_serial_jtag_driver_config_t config{}; config.rx_buffer_size=2048; config.tx_buffer_size=4096;
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&config));
#if defined(CONFIG_DOCK_EXPERIMENTAL_DIRECT_GPIO) || defined(CONFIG_DOCK_EXPERIMENTAL_DMA_RX)
    if(xTaskCreatePinnedToCore(task,"usb_api",8192,nullptr,3,nullptr,CONFIG_ESP_MAIN_TASK_AFFINITY)!=pdPASS) abort();
#else
    if(xTaskCreate(task,"usb_api",8192,nullptr,3,nullptr)!=pdPASS) abort();
#endif
}
}
