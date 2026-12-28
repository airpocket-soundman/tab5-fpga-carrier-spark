#pragma once
#include "lab.hpp"
namespace lab::gpu_scene2d {
bool supported(Scene);
// Caller owns begin_frame/end_frame. Geometry and physics run on the host;
// every pixel operation, additive blend, trail decay and Fire pixel runs on FPGA.
// While the link works, while_linked is called once (see Fpga::set_while_linked).
bool render(const Request &,Target,Work &,bool (*cancel)(void *),void *context,void (*while_linked)(void *)=nullptr,void *while_linked_context=nullptr);
// Flow only: solve the next frame ahead; render() uses it when the request is the same.
bool prepare(const Request &);
}
