#pragma once
// After a failed copy the CPU writes the strips for a short while, then the DMA gets another try:
// one late copy must not cost the speed until somebody selects the DMA again. Portable, any task.
#include <atomic>
#include <cstdint>
class CopyRest {
    std::atomic<std::uint32_t> until{0},count{0};std::atomic<bool> resting{false};std::atomic<const char *> why{"none"};
public:
    static constexpr std::uint32_t rest_ms=200;
    void failed(const char *problem,std::uint32_t now_ms) {why=problem;until=now_ms+rest_ms;resting=true;count.fetch_add(1);}
    bool over(std::uint32_t now_ms) { // true: the DMA may be used
        if(!resting.load())return true;
        if(std::int32_t(now_ms-until.load())<0)return false;
        resting=false;return true;
    }
    bool rests() const {return resting.load();}
    const char *problem() const {return why.load();} // of the last failure
    std::uint32_t failures() const {return count.load();}
    void clear() {resting=false;count=0;why="none";}
};
