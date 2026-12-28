#pragma once
#include "lab.hpp"
#include "../reference/cpp/integer_raster.hpp"
#include "fractal_reference.h"
#include "../bringup/tab5/main/triangle_model.h"
#include <vector>
namespace lab {
struct GpuTriangle { integer_raster::Vertex v[3]; uint16_t color; };
// Scenes drawn from the shared showcase meshes (demo_scenes.hpp).
inline bool uses_demo_mesh(const Request &r) {return r.scene==Scene::Polygon && r.polygon_demo!=PolygonDemo::Cubes;}
// Shared bounded polygon geometry: legacy Cubes unchanged, animated variants
// produce the same projected list for CPU integer and FPGA tile paths.
bool cube_triangles(const Request &,std::vector<GpuTriangle> &,Work &);
// Resident-model polygon scene (opt-in). One cube model (8 vertices, 12
// triangles, colours fixed at load) is posed per instance with the integer
// projection of triangle_model.h. CPU reference and FPGA path use the same
// poses and the same model_project, so they are comparable bit for bit. This
// is NOT pixel-identical to the floating point cube_triangles() scene.
constexpr int model_unit=1024;
struct ModelInstance { model_pose_t pose; model_screen_t screen[8]; int32_t xmin=0,xmax=0,ymin=0,ymax=0; bool any_valid=false; };
bool model_scene_enabled();
void set_model_scene(bool);
void model_cube(model_vertex_t vertices[8],model_triangle_t triangles[12]);
bool model_instances(const Request &,std::vector<ModelInstance> &,Work &);
bool model_cube_triangles(const Request &,std::vector<GpuTriangle> &,Work &);
// True when the instance can touch the 32x32 tile (conservative bounding box).
bool model_instance_touches_tile(const ModelInstance &,int tile_x,int tile_y);
fractal_config fractal_view(const Request &,int tile_x=0,int tile_y=0);
}
