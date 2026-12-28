#pragma once
#include "lab.hpp"
namespace lab {
inline bool fractal_live_scale_number_valid(double scale) { return scale==1.0 || scale==2.0 || scale==4.0; }
inline bool fractal_live_scale_valid(int scale) { return scale==1 || scale==2 || scale==4; }
inline bool fractal_live_active(Scene scene,bool running,bool measuring,bool single_step) {
    return running && !measuring && !single_step && (scene==Scene::Mandelbrot || scene==Scene::Julia);
}
inline bool fractal_live_request_motion(Scene scene,bool running,bool measuring,bool single_step) {
    return fractal_live_active(scene,running,measuring,single_step);
}
inline unsigned fractal_live_request_scale(Scene scene,bool running,bool measuring,bool single_step,unsigned selected) {
    return fractal_live_active(scene,running,measuring,single_step) && fractal_live_scale_valid(int(selected))?selected:1;
}
}
