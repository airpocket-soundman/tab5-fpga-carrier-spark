#pragma once
#include "lab.hpp"
#include <optional>
#include <cstring>

namespace lab {
enum class Raster { Legacy, IntegerG0 };
inline const char* raster_name(Raster r) {
    return r == Raster::Legacy ? "legacy_float" : "integer_g0";
}
inline const char *polygon_demo_name(PolygonDemo demo) {
    switch(demo) { case PolygonDemo::Cubes:return "cubes"; case PolygonDemo::Dancer:return "dancer"; case PolygonDemo::Robot:return "robot"; case PolygonDemo::City:return "city"; }
    return "invalid";
}
inline std::optional<PolygonDemo> parse_polygon_demo(const char *text) {
    if(!text)return std::nullopt;
    for(int i=0;i<4;++i)if(!std::strcmp(text,polygon_demo_name(PolygonDemo(i))))return PolygonDemo(i);
    return std::nullopt;
}
// Short name of what is on the screen: the demos of the polygon scene have their own.
inline const char *title(const Request &r) {
    static const char *demos[]={"Rotating cubes","Dancers","Robots","Neon city"};
    return r.scene==Scene::Polygon?demos[int(r.polygon_demo)]:name(r.scene);
}
// The badge: the backend that drew the picture on the screen, whatever is selected now.
inline const char *drawer_text(std::optional<Mode> drawn) {
    return !drawn ? "NOW: --" : *drawn==Mode::CPU ? "NOW: CPU" : "NOW: FPGA";
}
struct Configuration {
    Request request;
    Mode mode = Mode::CPU;
    Raster raster = Raster::Legacy;
    bool running = true;
};
struct SelectionPatch {
    std::optional<int> scene, load;
    std::optional<PolygonDemo> polygon_demo;
    std::optional<Mode> mode;
    std::optional<Raster> raster;
    std::optional<bool> running;
};
enum class SelectionError { None, InvalidArgument, Unavailable };
inline bool valid_configuration(const Configuration& c) {
    return int(c.request.scene)>=0 && int(c.request.scene)<scene_count &&
        c.request.load>=0 && c.request.load<load_count &&
        int(c.request.polygon_demo)>=0 && int(c.request.polygon_demo)<4 &&
        (c.mode==Mode::CPU || c.mode==Mode::FPGA) &&
        (c.raster==Raster::Legacy || c.raster==Raster::IntegerG0);
}

// The callback is a capability check only; no rendering or device access.
template<class Available>
SelectionError configure(Configuration& current, const SelectionPatch& patch, Available available) {
    auto next = current;
    if (patch.scene) next.request.scene = Scene(*patch.scene);
    if (patch.load) next.request.load = *patch.load;
    if (patch.mode) next.mode = *patch.mode;
    if (patch.raster) next.raster = *patch.raster;
    if (patch.running) next.running = *patch.running;
    if (patch.polygon_demo) next.request.polygon_demo = *patch.polygon_demo;
    if (!valid_configuration(next)) return SelectionError::InvalidArgument;
    if (!available(next.mode, next.raster, next.request.scene)) return SelectionError::Unavailable;
    next.request.frame = 0;
    current = next;  // Commit only after the complete candidate is validated.
    return SelectionError::None;
}

template<class Available>
int available_scene(const Configuration& config, int first, Available available) {
    if (!valid_configuration(config)) return -1;
    if (first < 0) first = 0;
    for (int s = first; s < scene_count; ++s)
        if (available(config.mode, config.raster, Scene(s))) return s;
    return -1;
}
template<class Available>
bool cycle_scene(Configuration& config, Available available) {
    if (!valid_configuration(config)) return false;
    for (int step = 1; step <= scene_count; ++step) {
        const int s = (int(config.request.scene) + step) % scene_count;
        if (available(config.mode, config.raster, Scene(s))) {
            config.request.scene = Scene(s); config.request.frame = 0; return true;
        }
    }
    return false;
}
template<class Available>
bool start_suite(Configuration& config, Available available) {
    const int first = available_scene(config, 0, available);
    if (first < 0) return false;
    config.request = {Scene(first), 0, 0};
    return true;
}
template<class Available>
bool advance_suite(Configuration& config, Available available) {
    if (!valid_configuration(config)) return false;
    auto next = config;
    if (++next.request.load == load_count) {
        next.request.load = 0;
        const int s = available_scene(next, int(next.request.scene) + 1, available);
        if (s < 0) return false;
        next.request.scene = Scene(s);
    }
    next.request.frame = 0; config = next; return true;
}
} // namespace lab
