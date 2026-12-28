#pragma once
#include "session.hpp"
#include <array>
// The buttons under the picture: what each one says, and whether a press does something now.
// A dark button still answers a press, with the reason (why).
namespace lab {
enum class MenuKey { Scene, Load, Drawer, Play, BenchThis, BenchAll, Setup };
constexpr int menu_keys=7;
struct MenuItem {const char *caption,*value;bool bright;const char *why;};
struct MenuState {
    Configuration configuration;
    bool measuring=false,suite=false; // suite: the measurement runs over all scenes
    bool linking=false;               // the connection to the FPGA is being made
    bool setup_open=false;
};
inline std::array<MenuItem,menu_keys> menu(const MenuState &s) {
    const char *busy=s.linking?"Connecting to the FPGA, one moment":s.measuring?"Benchmark running: press STOP first":nullptr;
    const bool free=!busy;const auto &c=s.configuration;
    return {{
        {"SCENE",title(c.request),free,busy},
        {"LOAD",load_name(c.request.load),free,busy},
        {"DRAW WITH",s.linking?"LINKING":c.mode==Mode::CPU?"CPU":"FPGA",free,busy},
        {s.measuring?"BENCHMARK":"LIVE",s.measuring?"STOP":c.running?"PLAYING":"PAUSED",!s.linking,s.linking?busy:nullptr},
        {"BENCHMARK",s.measuring && !s.suite?"RUNNING":"THIS",free,busy},
        {"BENCHMARK",s.measuring && s.suite?"RUNNING":"ALL",free,busy},
        {"SETUP",s.setup_open?"CLOSE":"OPEN",true,nullptr},
    }};
}
}
