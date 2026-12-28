#pragma once
#include "lab.hpp"
#include <array>
#include <memory>
#include <vector>

// The host computes geometry/physics only. A Draw is an operation, never a
// pre-rendered framebuffer. CPU and FPGA use the same ordered command list.
namespace lab::fluid { class Scene; }
namespace lab::scene2d {
enum class Kind { Pixel=0, Line=1, Rect=2, Add=3 };
// Twelve bytes: the list lies in PSRAM and is written once and read three times per picture.
// The device format has 16-bit coordinates anyway.
struct Draw {
    int x0:16,y0:16,x1:16,y1:16;
    uint32_t color:24; // RGB888; Add expands the old RGB565 pixel before addition.
    Kind kind:8;
    Draw()=default;
    constexpr Draw(Kind k,int ax,int ay,int bx,int by,uint32_t c):x0(ax),y0(ay),x1(bx),y1(by),color(c),kind(k) {}
};
static_assert(sizeof(Draw)==12);
// Rect bounds are inclusive. Line uses both original endpoints and clips only
// writes, preserving Bresenham's error phase across tile boundaries.
uint16_t pack(uint32_t rgb888);
// The colour field of Flow in four bytes per rectangle, sorted by tile, 32 pixels wide and as high as a strip: what the strip
// lists need, without the way over Draw and a sort into tiles. Drawn before the Draws.
struct Boxes {
    static constexpr unsigned begin=((width+31)/32)*((height+15)/16)+1;
    unsigned rows=32; // of a tile, 32 or 16: set before prepare()
    // Before the boxes their places: tile n owns list[list[n]]..list[list[n+1]]. Longer than
    // what is used.
    std::vector<uint32_t> list;
    std::array<uint16_t,64> ink{}; // RGB565 of a tone
    // Pixels in the tile, inclusive; columns c0, c1 are two pixels wide.
    static constexpr uint32_t pack(unsigned c0,unsigned y0,unsigned c1,unsigned y1,unsigned tone) {return tone<<18|y1<<13|y0<<8|c1<<4|c0;}
    static constexpr int x0(uint32_t b) {return int(b&15)*2;}
    static constexpr int x1(uint32_t b) {return int(b>>4&15)*2+1;}
    static constexpr int y0(uint32_t b) {return int(b>>8&31);}
    static constexpr int y1(uint32_t b) {return int(b>>13&31);}
    static constexpr unsigned tone(uint32_t b) {return b>>18;}
};
void apply(const Draw &,Target);
void apply(const std::vector<Draw> &,Target);
void fade(Target); // Exact original Flow trail rule: each 5/6/5 component*29/32.

class Scene {
public:
    Scene();
    ~Scene();
    // Wire / Particles / Galaxy: a pure function of the request. Flow continues the solved
    // run held here (fluid_scene.hpp); with a place for boxes its colour field goes there and
    // is not in the Draws. The other scenes have no boxes.
    bool prepare(const Request &,std::vector<Draw> &,Work &,Boxes * =nullptr);
private:
    std::unique_ptr<fluid::Scene> fluid_;
};
}
