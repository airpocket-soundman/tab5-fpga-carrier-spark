#pragma once
#include "dma_stream_profile.hpp"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

// Single ISR producer / single task consumer. On the device the storage is the DMA ring
// itself: the ISR only publishes how far the ring is filled. The block
// that the DMA fills is never handed out. A reader that falls a whole ring behind can still
// be overwritten; only the CRC notices that.
// The PC tests use separate storage, where push() copies.
namespace dma_stream {
struct Queue {
    static constexpr std::uint32_t capacity=stash_bytes,block=block_bytes;
#ifdef ESP_PLATFORM
    std::uint8_t *bytes=nullptr;
    static constexpr std::uint32_t guard=2*block;
#else
    static constexpr std::uint32_t guard=block;
    alignas(4) std::uint8_t bytes[capacity]{};
#endif
    std::atomic<std::uint32_t> write{0},read{0};
    void reset() {write.store(0);read.store(0);}
    // Consumer-only boundary operation. Caller must have validation OFF and
    // the sample clock unmapped: no bytes for the next reply can be published.
    // A later ISR publication is deliberately retained, including partial carry.
    std::uint32_t discard_published() {
        const auto boundary=write.load(std::memory_order_acquire);
        const auto previous=read.load(std::memory_order_relaxed);
        read.store(boundary,std::memory_order_release);return boundary-previous;
    }
    bool push(const void *data,std::size_t size) {
        const auto w=write.load(std::memory_order_relaxed);
        const auto r=read.load(std::memory_order_acquire);
        if(!data || size!=block || w-r>capacity-guard) return false;
        if(data!=bytes+w%capacity)std::memcpy(bytes+w%capacity,data,block);
        write.store(w+block,std::memory_order_release);return true;
    }
    // Zero-copy read of the oldest block; release() hands it back to the ISR.
    const std::uint8_t *front(std::uint32_t &offset) const {
        const auto r=read.load(std::memory_order_relaxed);
        if(write.load(std::memory_order_acquire)-r<block)return nullptr;
        offset=r;return bytes+r%capacity;
    }
    void release() {read.store(read.load(std::memory_order_relaxed)+block,std::memory_order_release);}
    bool pop(void *out,std::uint32_t &offset) {
        const auto r=read.load(std::memory_order_relaxed);
        if(!out || write.load(std::memory_order_acquire)-r<block) return false;
        std::memcpy(out,bytes+r%capacity,block);offset=r;
        read.store(r+block,std::memory_order_release);return true;
    }
};
// Task-only absolute cursor. ISR still publishes only modulo32 coordinates.
struct AbsoluteConsumer {
    std::uint32_t local=0;
    std::uint64_t absolute=0;
    void reset(std::uint32_t origin=0){local=origin;absolute=origin;}
    bool advance(std::uint32_t observed,std::uint32_t count,std::uint64_t &begin) {
        if(observed!=local || count>Queue::capacity || count%Queue::block || absolute>std::numeric_limits<std::uint64_t>::max()-count)return false;
        begin=absolute;absolute+=count;local+=count;return true;
    }
};
#ifdef ESP_PLATFORM
static_assert(!scaled || ring_bytes==stash_bytes,"The queue is the DMA ring itself");
#endif
static_assert((std::uint64_t(1)<<32)%Queue::capacity==0 && (std::uint64_t(1)<<32)%ring_bytes==0);
constexpr std::uint64_t absolute_position(std::uint64_t base,std::uint32_t base_local,std::uint32_t current){return base+std::uint32_t(current-base_local);}
static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
}
