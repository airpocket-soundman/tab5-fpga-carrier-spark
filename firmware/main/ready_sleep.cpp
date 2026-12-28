#include "ready_sleep.hpp"
#include "link_profile_steps.hpp"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <atomic>
namespace ready_sleep {
namespace {
constexpr gpio_num_t pin=GPIO_NUM_45;
std::atomic<bool> on{true};std::atomic<std::uint32_t> slept{0};
SemaphoreHandle_t reached=nullptr;bool usable=false,tried=false;
// The level holds, so the interrupt switches itself off; the next wait() switches it on again.
void IRAM_ATTR at_level(void *) {
    gpio_intr_disable(pin);link_steps::interrupted.store(link_steps::now(),std::memory_order_relaxed);
    BaseType_t woken=pdFALSE;xSemaphoreGiveFromISR(reached,&woken);if(woken)portYIELD_FROM_ISR();
}
bool prepare() {
    if(tried)return usable;
    tried=true;reached=xSemaphoreCreateBinary();
    if(!reached)return false;
    gpio_intr_disable(pin);
    const auto installed=gpio_install_isr_service(0); // the touch controller may have done it
    usable=(installed==ESP_OK || installed==ESP_ERR_INVALID_STATE) && gpio_isr_handler_add(pin,at_level,nullptr)==ESP_OK;
    gpio_intr_disable(pin);
    return usable;
}
}
void select(bool wanted) {on=wanted;}
bool selected() {return on;}
std::uint32_t waits() {return slept;}
void wait(int level,std::int64_t until) {
    link_steps::interrupted.store(link_steps::now(),std::memory_order_relaxed);
    if(!on || gpio_get_level(pin)==level || !prepare())return;
    (void)xSemaphoreTake(reached,0);
    // A level interrupt cannot miss a change between the look above and here.
    gpio_set_intr_type(pin,level?GPIO_INTR_HIGH_LEVEL:GPIO_INTR_LOW_LEVEL);
    ++slept;gpio_intr_enable(pin);
    while(gpio_get_level(pin)!=level) {
        const auto left=until-esp_timer_get_time();if(left<=0)break;
        if(xSemaphoreTake(reached,pdMS_TO_TICKS(left/1000)+1)==pdTRUE)break;
    }
    gpio_intr_disable(pin);
}
}
