#pragma once
// ShapoGFX on the Tab5: drawn by both cores, by the FPGA, or shared between them.
// Every render call runs on the main task (core 0) or on the helper (core 1), never on
// the USB task: IDF 5.5.2 does not save the SIMD state of two tasks on one core correctly.
#include "cJSON.h"
#include <cstdint>
namespace lab::sgfx {
struct Host {
    std::uint16_t *const *buffers;      // three pictures in external memory
    std::uint16_t *spare;               // a fourth one, never shown
    const int *front;                   // the buffer on screen
    void *context;
    void (*show)(void *context,int index);          // called with the display lock held
    void (*note)(void *context,const char *a,const char *b); // the same
};
// The demos of the SCENE button, after those of the lab.
inline constexpr int demo_count=3;
const char *demo_title(int demo);
// The functions below expect the display lock, except turn().
void play(int demo,int load,bool fpga,bool running); // goes on from the pose on the screen
double rate();       // pictures shown per second since the last change
bool wanted();       // the main loop should call turn() instead of its own frame
void stop();         // back to the lab demos
bool active();
bool by_fpga();      // the pictures come from the FPGA (or are shared with it)
void turn(const Host &host);
void release();      // internal memory back; the main task only, not inside turn()
void add_status(cJSON *data);
cJSON *command(const cJSON *request); // {"cmd":"sgfx","action":...}
}
