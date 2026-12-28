#pragma once
// The link's DMA has a deadline (a small FIFO in the receiver, the clock of the sender), a copy to
// the PSRAM has none: no copy starts while the link moves bytes, and the link waits for the copy
// that runs. Both sides announce themselves first and look at the other one afterwards, so they
// cannot both go on. Portable; one link task, one copying task at a time.
#include <atomic>
namespace bus_turns {
class Turns {
    std::atomic<bool> link{false},copy{false};
public:
    // Before the link moves bytes. ended(): the copy that was started is over.
    // late(): the wait has taken longer than any copy. False then: the link goes on all the same.
    template<class Ended,class Late> bool link_begin(Ended &&ended,Late &&late) {
        link.store(true);
        // After late() the first question again: the task may have slept between the two.
        while(copy.load() && !ended())if(late() && copy.load() && !ended())return false;
        return true;
    }
    void link_end() {link.store(false);}
    // Before a copy starts. False: the link has kept the bus for too long.
    template<class Late> bool copy_begin(Late &&late) {
        for(;;) {
            copy.store(true);
            if(!link.load())return true;
            copy.store(false);
            while(link.load())if(late() && link.load())return false;
        }
    }
    void copy_end() {copy.store(false);}
};
}
