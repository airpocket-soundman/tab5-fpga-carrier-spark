#pragma once
#include <stdint.h>
#include <stdbool.h>

// Diagnostic CPU G0 reference; full 32x32 scan, exact integer top-left/Z rules.
typedef struct { int16_t x,y; uint16_t z; } triangle_vertex;
typedef struct { triangle_vertex v[3]; uint16_t color; } triangle_command;
static inline int64_t triangle_edge(triangle_vertex a,triangle_vertex b,int64_t x,int64_t y) {
    return ((int64_t)b.x-a.x)*(y-a.y)-((int64_t)b.y-a.y)*(x-a.x);
}
static inline bool triangle_inclusive(triangle_vertex a,triangle_vertex b) {
    return b.y<a.y || (b.y==a.y && b.x>a.x);
}
static inline unsigned triangle_reference_draw(const triangle_command *cmd,uint16_t color[1024],uint16_t depth[1024]) {
    triangle_vertex a=cmd->v[0],b=cmd->v[1],c=cmd->v[2];
    int64_t area=triangle_edge(a,b,c.x,c.y);
    if(area==0) return 0;
    if(area<0) { triangle_vertex tmp=b;b=c;c=tmp;area=-area; }
    unsigned written=0;
    for(unsigned y=0;y<32;y++) for(unsigned x=0;x<32;x++) {
        const int64_t px=x*16+8,py=y*16+8;
        const int64_t wa=triangle_edge(b,c,px,py),wb=triangle_edge(c,a,px,py),wc=triangle_edge(a,b,px,py);
        if(!(wa>0 || (wa==0 && triangle_inclusive(b,c))) ||
           !(wb>0 || (wb==0 && triangle_inclusive(c,a))) ||
           !(wc>0 || (wc==0 && triangle_inclusive(a,b)))) continue;
        const uint16_t z=(uint16_t)((wa*a.z+wb*b.z+wc*c.z)/area);
        const unsigned i=y*32+x;
        if(z>depth[i]) { color[i]=cmd->color;depth[i]=z;written++; }
    }
    return written;
}
// First is a single triangle. Later draws exercise overlap, reverse winding,
// equal-depth rejection, signed off-tile clipping and degeneracy.
static const triangle_command triangle_scene[]={
    {{{32,32,100},{464,64,500},{80,464,900}},0xf800},
    {{{128,16,600},{496,464,600},{16,400,600}},0x07e0},
    {{{16,400,600},{496,464,600},{128,16,600}},0x001f},
    {{{-80,160,1100},{240,-48,1100},{200,416,1100}},0xffe0},
    {{{0,0,65535},{256,256,65535},{496,496,65535}},0xffff}
};
