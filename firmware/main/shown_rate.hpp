#pragma once
#include "lineup.hpp"
#include <cstdio>
// Pictures that reached the screen per second of LIVE, by the clock: not a rate worked out
// from the drawing time. A new generation (another scene, drawer, pause ...) starts again.
namespace lab {
class ShownRate {
    uint32_t token=0,pictures=0;int64_t begin=0;bool started=false;double rate=0;
public:
    static constexpr int64_t window_us=2000000;
    // One more picture was shown at now. True: fps() has a new value.
    bool shown(uint32_t generation,int64_t now) {
        if(!started || token!=generation) {started=true;token=generation;pictures=0;begin=now;rate=0;return false;}
        ++pictures;if(now-begin<window_us)return false;
        rate=pictures*1e6/double(now-begin);begin=now;pictures=0;return true;
    }
    double fps() const {return rate;} // 0: not known yet
};
// 0.45, 9.87, 22.6
inline const char *fps_text(double fps,char *out,size_t size) {std::snprintf(out,size,fps<9.995?"%.2f":"%.1f",fps);return out;}
}
