#pragma once

#include <cstdint>

namespace vertex::core
{

// Which of N transmit slots a controller still holds, for a controller that finishes frames in
// order and may lose one without reporting it: the TWAI at a bus-off (#51). Not thread safe: the
// caller masks the interrupt that completes. N is a power of two.
template <uint32_t N>
class TxWindow
{
    static_assert(N > 0 && (N & (N - 1U)) == 0, "the counters wrap onto the slots");

  public:
    __attribute__((always_inline)) inline uint32_t pending() const { return submitted_ - done_; }
    bool full() const { return pending() >= N; }
    // The slot of the next frame; free while the window is not full.
    uint32_t next() const { return submitted_ % N; }
    void submit() { ++submitted_; }

    // The controller reported the frame in `slot`. Older pending frames got no report and are
    // free too; a report for a slot already freed changes nothing.
    __attribute__((always_inline)) inline void complete(uint32_t slot)
    {
        const uint32_t older = (slot - done_) % N;
        if (older < pending()) {
            done_ += older + 1U;
        }
    }

    // The controller still holds only the newest `held` frames: the older ones are lost.
    void keep(uint32_t held)
    {
        if (held < pending()) {
            done_ = submitted_ - held;
        }
    }

  private:
    uint32_t submitted_ = 0;
    uint32_t done_ = 0;
};

} // namespace vertex::core
