#include "picture_out.hpp"
#include "bsp/esp-bsp.h"
#include "driver/ppa.h"
#include "esp_cache.h"
#include "esp_timer.h"
#include <atomic>
#include "esp_lcd_mipi_dsi.h"
#include "esp_lvgl_port.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// The BSP keeps its panel handle private. The linker routes its call here (--wrap).
static esp_lcd_panel_handle_t panel=nullptr;
extern "C" lv_display_t *__real_lvgl_port_add_disp_dsi(const lvgl_port_display_cfg_t *,const lvgl_port_display_dsi_cfg_t *);
extern "C" lv_display_t *__wrap_lvgl_port_add_disp_dsi(const lvgl_port_display_cfg_t *cfg,const lvgl_port_display_dsi_cfg_t *dsi) {
    panel=cfg->panel_handle;return __real_lvgl_port_add_disp_dsi(cfg,dsi);
}
namespace lab::picture_out {
namespace {
ppa_client_handle_t client=nullptr;
SemaphoreHandle_t idle=nullptr;
void *frame=nullptr;
std::atomic<unsigned> burst{0},wanted_burst{128};
std::int64_t begun=0;std::atomic<std::uint32_t> busy_us{0},pictures{0},waited_us{0};
bool IRAM_ATTR done(ppa_client_handle_t,ppa_event_data_t *,void *) {
    busy_us.fetch_add(std::uint32_t(esp_timer_get_time()-begun));pictures.fetch_add(1);
    BaseType_t woken=pdFALSE;xSemaphoreGiveFromISR(idle,&woken);return woken==pdTRUE;
}
}
Times times() {return {busy_us.load(),pictures.load(),waited_us.load()};}
void set_burst(unsigned bytes) {wanted_burst=bytes;}
bool prepare(lv_display_t *display) {
    if(frame && burst!=wanted_burst) { // the driver takes the burst with the client
        finish();if(ppa_unregister_client(client)==ESP_OK) {client=nullptr;frame=nullptr;}
    }
    if(frame)return true;
    if(!panel || lv_display_get_rotation(display)!=LV_DISPLAY_ROTATION_90)return false;
    void *buffer=nullptr;
    if(esp_lcd_dpi_panel_get_frame_buffer(panel,1,&buffer)!=ESP_OK || !buffer)return false;
    if(!idle) {idle=xSemaphoreCreateBinary();if(!idle)return false;xSemaphoreGive(idle);}
    ppa_client_config_t config{};config.oper_type=PPA_OPERATION_SRM;config.max_pending_trans_num=1;
    // With 16 bytes one picture took 22 ms: no more than 45 pictures a second, whoever drew them.
    // The strip reader, whose data cannot wait, has a higher priority on its own DMA and a long ring.
    burst=wanted_burst.load();
    config.data_burst_length=burst==128?PPA_DATA_BURST_LENGTH_128:burst==64?PPA_DATA_BURST_LENGTH_64:burst==32?PPA_DATA_BURST_LENGTH_32:PPA_DATA_BURST_LENGTH_16;
    if(ppa_register_client(&config,&client)!=ESP_OK)return false;
    ppa_event_callbacks_t callbacks{};callbacks.on_trans_done=done;
    if(ppa_client_register_event_callbacks(client,&callbacks)!=ESP_OK) {ppa_unregister_client(client);client=nullptr;return false;}
    frame=buffer;return true;
}
void finish() {if(idle) {xSemaphoreTake(idle,portMAX_DELAY);xSemaphoreGive(idle);}}
long compare(const std::uint16_t *pixels,int width,int height,const lv_area_t &area) {
    if(!frame || area.x2-area.x1+1!=width || area.y2-area.y1+1!=height)return -1;
    finish();
    if(esp_cache_msync(frame,BSP_LCD_H_RES*BSP_LCD_V_RES*2,ESP_CACHE_MSYNC_FLAG_DIR_M2C)!=ESP_OK)return -1;
    const auto *panel_pixels=static_cast<const std::uint16_t *>(frame);long wrong=0;
    for(int y=0;y<height;++y)for(int x=0;x<width;++x)
        wrong+=panel_pixels[(BSP_LCD_V_RES-1-(area.x1+x))*BSP_LCD_H_RES+area.y1+y]!=pixels[y*width+x];
    return wrong;
}
bool show(const std::uint16_t *pixels,int width,int height,const lv_area_t &area) {
    if(!frame || area.x1<0 || area.y1<0 || area.x2>=BSP_LCD_V_RES || area.y2>=BSP_LCD_H_RES)return false;
    ppa_srm_oper_config_t c{};
    c.in.buffer=pixels;c.in.pic_w=width;c.in.pic_h=height;c.in.block_w=width;c.in.block_h=height;c.in.srm_cm=PPA_SRM_COLOR_MODE_RGB565;
    c.out.buffer=frame;c.out.buffer_size=BSP_LCD_H_RES*BSP_LCD_V_RES*2;c.out.pic_w=BSP_LCD_H_RES;c.out.pic_h=BSP_LCD_V_RES;
    // The mapping of esp_lvgl_port's own 90-degree rotation.
    c.out.block_offset_x=area.y1;c.out.block_offset_y=BSP_LCD_V_RES-area.x2-1;c.out.srm_cm=PPA_SRM_COLOR_MODE_RGB565;
    c.rotation_angle=PPA_SRM_ROTATION_ANGLE_90;
    c.scale_x=float(area.x2-area.x1+1)/width;c.scale_y=float(area.y2-area.y1+1)/height;
    c.mode=PPA_TRANS_MODE_NON_BLOCKING;
    const auto asked=esp_timer_get_time();xSemaphoreTake(idle,portMAX_DELAY);
    begun=esp_timer_get_time();waited_us.fetch_add(std::uint32_t(begun-asked));
    if(ppa_do_scale_rotate_mirror(client,&c)==ESP_OK)return true;
    xSemaphoreGive(idle);return false;
}
}
