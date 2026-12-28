#pragma once
#include <cstdint>

namespace lab {
// Animation pose time, independent of the number of frames actually rendered.
class PolygonLiveClock {
public:
    static constexpr uint32_t tick_hz=30,parts=8;
    struct Pose {uint32_t frame;uint8_t part;}; // part: eighths of a tick
    uint32_t frame(bool enabled, uint32_t generation, uint32_t requested_frame, int64_t now_us) {return pose(enabled,generation,requested_frame,now_us).frame;}
    Pose pose(bool enabled, uint32_t generation, uint32_t requested_frame, int64_t now_us) {
        if(!enabled) { active_=false; return {requested_frame,0}; }
        if(!active_ || generation_!=generation || now_us<epoch_us_) {
            active_=true;generation_=generation;epoch_frame_=requested_frame;epoch_us_=now_us;
        }
        const uint64_t elapsed=uint64_t(now_us-epoch_us_);
        const uint64_t fine=(elapsed/1000000)*(tick_hz*parts)+(elapsed%1000000)*(tick_hz*parts)/1000000;
        return {epoch_frame_+uint32_t(fine/parts),uint8_t(fine%parts)}; // Request.frame uses modulo-2^32 ticks.
    }
private:
    bool active_=false;
    uint32_t generation_=0,epoch_frame_=0;
    int64_t epoch_us_=0;
};
}
