#pragma once
#include "lab.hpp"
#include <cstdio>
// How fast the FPGA pictures come back, over one or more pictures drawn in strips.
namespace lab {
struct LinkTotal {
    uint64_t pictures=0,reply_bytes=0,list_bytes=0,link_us=0;uint32_t line_hz=0; // 8 data wires
    void add(const Work &w,uint32_t rx_hz) {
        if(!w.strip_link_us || !w.strip_replies)return;
        ++pictures;reply_bytes+=w.strip_reply_bytes;list_bytes+=w.strip_list_bytes;link_us+=w.strip_link_us;line_hz=rx_hz;
    }
    double line_mbps() const {return line_hz*8e-6;}
    // What really came over the wires, per time the link was busy (sending and waiting included).
    double data_mbps() const {return link_us?reply_bytes*8./link_us:0;}
    // The same time, counted in finished pixels: the replies are compressed.
    double pixel_mbps() const {return link_us?pictures*(width*height*16.)/link_us:0;}
    bool text(char *out,size_t size,const char *before) const {
        if(!pictures)return false;
        std::snprintf(out,size,"%sline %.0f Mbps / data %.1f / as pixels %.0f | in %.0f KB, out %.0f KB, %.1f ms a picture",before,line_mbps(),data_mbps(),pixel_mbps(),
            reply_bytes*1e-3/pictures,list_bytes*1e-3/pictures,link_us*1e-3/pictures);
        return true;
    }
};
}
