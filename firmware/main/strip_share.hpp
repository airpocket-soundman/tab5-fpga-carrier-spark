#pragma once
// The strips of one picture that were received but not expanded yet. One task adds them;
// that task and one other expand them, whoever is free. Nobody waits here.
#include <atomic>
#include <cstdint>
namespace strip_share {
template<class Item,unsigned Count> class Share {
    Item items[Count]{};
    std::atomic<unsigned> ready{0},taken{0},finished{0};
public:
    static constexpr unsigned count=Count;
    void reset() {ready.store(0);taken.store(0);finished.store(0);} // in this order: a task that looks for work now finds none
    unsigned size() const {return ready.load(std::memory_order_relaxed);}
    Item *next() {const auto n=size();return n<Count?&items[n]:nullptr;} // only the adding task
    // All that were added are expanded. Only meaningful once nothing more is added.
    bool done() const {return finished.load(std::memory_order_acquire)==ready.load(std::memory_order_acquire);}
    unsigned backlog() const {const auto t=taken.load(std::memory_order_relaxed),r=size();return r>t?r-t:0;}
    void add() {ready.fetch_add(1,std::memory_order_release);}
    // Runs work(item) for one strip. False: there is none at the moment.
    template<class Work> bool one(Work &&work) {
        auto t=taken.load(std::memory_order_relaxed);
        do if(t>=ready.load(std::memory_order_acquire))return false;
        while(!taken.compare_exchange_weak(t,t+1,std::memory_order_acq_rel,std::memory_order_relaxed));
        work(items[t]);finished.fetch_add(1,std::memory_order_release);return true;
    }
};
}
