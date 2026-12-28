#pragma once
// The places where the ShapoGFX demo (experiments/shapogfx) joins this program. Its make_src.sh
// puts sgfx_app.hpp here; without it every hook does nothing.
#if __has_include("sgfx_app.hpp")
#include "sgfx_app.hpp"
#else
#include "cJSON.h"
#include <cstdint>
namespace lab::sgfx {
struct Host {
    std::uint16_t *const *buffers;std::uint16_t *spare;const int *front;void *context;
    void (*show)(void *context,int index);void (*note)(void *context,const char *a,const char *b);
};
inline constexpr int demo_count=0;
inline const char *demo_title(int) {return "";}
inline void play(int,int,bool,bool) {}
inline double rate() {return 0;}
inline bool wanted() {return false;}
inline void stop() {}
inline void release() {}
inline bool active() {return false;}
inline bool by_fpga() {return false;}
inline void turn(const Host &) {}
inline void add_status(cJSON *) {}
inline cJSON *command(const cJSON *) {return nullptr;}
}
#endif
