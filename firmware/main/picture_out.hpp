#pragma once
// Finished picture -> panel frame buffer by the PPA (rotated 90 degrees), without the CPU
// touching a pixel. LVGL keeps the screen around the picture.
#include "lvgl.h"
#include <cstdint>
namespace lab::picture_out {
// False when the panel does not expose a frame buffer; the caller then uses LVGL.
// Sums since the start: how long the PPA worked, and how long show() waited for the picture before.
struct Times {std::uint32_t busy_us,pictures,waited_us;};
Times times();
void set_burst(unsigned bytes); // 16, 32, 64 or 128; from the next picture on
bool prepare(lv_display_t *display);
// Starts the copy and returns. A copy still running is waited for first, so the caller may
// reuse the picture before the previous one. area is in LVGL (rotated) coordinates.
bool show(const std::uint16_t *pixels,int width,int height,const lv_area_t &area);
void finish();
// Reads the panel frame buffer back and counts pixels that differ from the picture; -1 when
// there is no frame buffer. Diagnostic, blocks the caller.
long compare(const std::uint16_t *pixels,int width,int height,const lv_area_t &area);
}
