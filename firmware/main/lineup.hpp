#pragma once
#include "session.hpp"
// The demos behind the SCENE button, the chart and BENCHMARK ALL, best first. Fire, the particle
// vortex and the galaxy are not shown any more; their code, scene numbers and the PC command
// "suite" (every scene of lab.hpp) are unchanged.
namespace lab {
struct Demo {Scene scene;PolygonDemo polygon=PolygonDemo::Cubes;};
constexpr Demo lineup[]={{Scene::Polygon,PolygonDemo::City},{Scene::Polygon,PolygonDemo::Robot},{Scene::Polygon,PolygonDemo::Dancer},
    {Scene::Flow},{Scene::Mandelbrot},{Scene::Julia},{Scene::Polygon,PolygonDemo::Cubes},{Scene::Wire}};
constexpr int lineup_count=int(sizeof(lineup)/sizeof(*lineup));
inline Request demo_request(int at,int load=0) {Request r;r.scene=lineup[at].scene;r.polygon_demo=lineup[at].polygon;r.load=load;return r;}
// -1: a scene that only the PC can choose.
inline int lineup_index(const Request &r) {
    for(int i=0;i<lineup_count;++i)if(lineup[i].scene==r.scene && (r.scene!=Scene::Polygon || lineup[i].polygon==r.polygon_demo))return i;
    return -1;
}
// usable(mode, raster, request): a capability check only.
template<class Usable> int usable_demo(const Configuration &c,int first,Usable usable) {
    for(int i=first;i<lineup_count;++i)if(usable(c.mode,c.raster,demo_request(i,c.request.load)))return i;
    return -1;
}
template<class Usable> bool next_demo(Configuration &c,Usable usable) {
    if(!valid_configuration(c))return false;
    int at=usable_demo(c,lineup_index(c.request)+1,usable);
    if(at<0)at=usable_demo(c,0,usable);
    if(at<0)return false;
    c.request=demo_request(at,c.request.load);return true;
}
template<class Usable> bool start_lineup(Configuration &c,Usable usable) {
    if(!valid_configuration(c))return false;
    const int at=usable_demo(c,0,usable);if(at<0)return false;
    c.request=demo_request(at);return true;
}
// Every load of a demo, then the next demo.
template<class Usable> bool advance_lineup(Configuration &c,Usable usable) {
    const int at=valid_configuration(c)?lineup_index(c.request):-1;if(at<0)return false;
    if(c.request.load+1<load_count) {c.request=demo_request(at,c.request.load+1);return true;}
    const int next=usable_demo(c,at+1,usable);if(next<0)return false;
    c.request=demo_request(next);return true;
}
}
