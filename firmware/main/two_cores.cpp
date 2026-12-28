#include "two_cores.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
namespace two_cores {
namespace {
struct Job {void (*work)(void *,int);void *context;} job;
TaskHandle_t helper=nullptr;SemaphoreHandle_t done=nullptr;
void help(void *) {
    for(;;) {ulTaskNotifyTake(pdTRUE,portMAX_DELAY);job.work(job.context,1);xSemaphoreGive(done);}
}
}
void run(void (*work)(void *,int),void *context) { // one caller: the drawing task
    if(!done)done=xSemaphoreCreateBinary();
    if(done && !helper && xTaskCreatePinnedToCore(help,"second_core",4096,nullptr,4,&helper,1-xPortGetCoreID())!=pdPASS)helper=nullptr;
    if(!helper) {work(context,0);return;}
    job={work,context};xTaskNotifyGive(helper);work(context,0);xSemaphoreTake(done,portMAX_DELAY);
}
}
