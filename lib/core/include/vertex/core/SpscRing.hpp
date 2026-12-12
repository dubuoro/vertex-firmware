#pragma once

#include <array>
#include <atomic>
#include <cstdint>

namespace vertex::core
{

// Hands items from one producer to one consumer without a lock (conventions §6): one side may be
// an interrupt. push() is inlined into its caller, so that it lives where an interrupt does; T is
// copied by value. N is a power of two.
template <typename T, uint32_t N>
class SpscRing
{
    static_assert(N > 0 && (N & (N - 1U)) == 0, "the counters wrap onto the ring");

  public:
    // False when the ring is full: the item is not taken, and is counted in dropped().
    [[nodiscard]] __attribute__((always_inline)) inline bool push(const T& item)
    {
        const uint32_t head = head_.load(std::memory_order_relaxed);
        if (head - tail_.load(std::memory_order_acquire) == N) {
            // One producer, so a load and a store: the Cortex-M0+ has no read-modify-write.
            dropped_.store(dropped_.load(std::memory_order_relaxed) + 1U,
                           std::memory_order_relaxed);
            return false;
        }
        items_[head % N] = item;
        head_.store(head + 1U, std::memory_order_release);
        return true;
    }

    // The oldest item, or false when there is none.
    [[nodiscard]] bool pop(T& out)
    {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return false;
        }
        out = items_[tail % N];
        tail_.store(tail + 1U, std::memory_order_release);
        return true;
    }

    uint32_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

  private:
    std::array<T, N> items_{};
    std::atomic<uint32_t> head_{0};    // written by the producer
    std::atomic<uint32_t> tail_{0};    // written by the consumer
    std::atomic<uint32_t> dropped_{0}; // written by the producer
};

} // namespace vertex::core
