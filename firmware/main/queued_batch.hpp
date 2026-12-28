#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

// Bounded single-producer/single-consumer submission queue. No allocation,
// sleeping or prediction. A transport worker takes only already queued items.
// Payloads are copied: caller storage may be reused after successful submit.
// take() releases queue capacity, NOT completion; caller must acknowledge only
// after the physical response is validated. A failed in-flight batch must not
// be retried automatically (partial device execution may be indeterminate).
namespace queued_batch {
template<class Payload, std::size_t Capacity> class Queue {
    static_assert(Capacity > 0 && Capacity < 0x80000000u, "bounded capacity");
    static_assert((Capacity & (Capacity-1))==0, "power-of-two capacity for index wrap");
    static_assert(std::is_trivially_copyable<Payload>::value, "owned fixed payload");
public:
    struct Item { Payload payload; std::uint32_t ticket; std::uint16_t group; bool fence; };
    bool submit(const Payload &payload, std::uint16_t group=0, bool fence=false) {
        const auto w=write_.load(std::memory_order_relaxed);
        const auto r=read_.load(std::memory_order_acquire);
        if (w-r==Capacity) return false;
        slots_[w%Capacity]={payload,w+1,group,fence};
        write_.store(w+1,std::memory_order_release);
        return true;
    }
    // Only the consumer calls take; output must hold limit Items.
    std::size_t take(Item *output,std::size_t limit) {
        if (!output || !limit) return 0;
        const auto r=read_.load(std::memory_order_relaxed);
        const auto w=write_.load(std::memory_order_acquire);
        const auto available=static_cast<std::size_t>(w-r);
        if (!available) return 0;
        const auto first=slots_[r%Capacity];
        std::size_t n=0;
        while(n<available && n<limit) {
            const auto &item=slots_[(r+n)%Capacity];
            if(n && (first.fence || item.fence || item.group!=first.group)) break;
            output[n++]=item;
        }
        read_.store(r+static_cast<std::uint32_t>(n),std::memory_order_release);
        return n;
    }
private:
    Item slots_[Capacity]{};
    std::atomic<std::uint32_t> write_{0},read_{0};
};
}
