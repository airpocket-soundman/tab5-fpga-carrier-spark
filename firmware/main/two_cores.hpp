#pragma once
// Runs the same function on both cores and returns when both are done.
namespace two_cores {
void run(void (*work)(void *context,int core),void *context); // core: 0 the caller's, 1 the other
}
