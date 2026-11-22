// A fake ring for the motion-architecture spike (#20): the 64 x 1 KB lookahead of #12. Bytes
// handed over are committed and cannot be changed; the only way to drop them is an abort.
// Everything emitted is recorded so that tests can decode the edges. Throwaway.
#pragma once

#include <vector>

#include "types.h"

namespace vertex::spike
{

struct StreamCounts
{
    uint64_t edges[AXES] = {};  // rising STEP edges
    int64_t pos[AXES] = {};     // +1 per edge with DIR high, -1 with DIR low
};

class RingSink
{
public:
    // 64 MB: 33 s of stream at 2 MHz. Owned by the sink, on the host heap.
    static constexpr size_t RECORD_CAP = 64U * 1024U * 1024U;
    static constexpr size_t SNAP = 2 * RING_BUFS;

    /// `depth` buffers may be committed ahead of the DMA (at most RING_BUFS).
    void init(size_t depth);
    size_t depth() const { return depth_; }

    bool hasRoom() const { return !aborted_ && committed_ - finished_ < depth_; }
    void commit(const uint8_t* data, size_t n);
    void finishOne() { ++finished_; }

    uint64_t committedBuffers() const { return committed_; }
    uint64_t finishedBuffers() const { return finished_; }
    Tick committedTick() const { return committed_ * BUF_BYTES; }
    Tick playedTick() const { return finished_ * BUF_BYTES; }
    /// How many buffers (of the ring) are owned by the DMA right now.
    size_t owned() const { return static_cast<size_t>(committed_ - finished_); }

    /// Step edges and position in bytes [0, tick), from the per-buffer counts the sink keeps and
    /// the bytes of the one buffer `tick` falls in (still in the ring): the stream position
    /// alone, without rescanning what came before. `tick` must lie in the committed window.
    bool countsAt(Tick tick, StreamCounts& out) const;

    /// Abort at `at_tick` (not before the DMA position): the stream ends at the first tick at or
    /// after it that no STEP lane is high (a pulse in progress is completed, never cut), and
    /// nothing after it is emitted. A pulse that runs into the end of the committed data has no
    /// tail to complete it, so the cut moves back to before that pulse (#54). Returns the tick
    /// the stream ends at.
    Tick abortAt(Tick at_tick);
    bool aborted() const { return aborted_; }
    /// Starts a new stream after an abort: the rest of the buffer the cut fell in is idle (STEP
    /// low, DIR as at the cut) and emission resumes at the next buffer boundary. Returns that
    /// tick; the generator restarts there. Counts and recording carry on from the cut.
    Tick restart();

    const uint8_t* record() const { return rec_; }
    size_t recordedBytes() const { return rec_bytes_; }
    bool recordOverflowed() const { return rec_overflow_; }
    /// Counts from the whole recording (what the hardware PCNT would show).
    StreamCounts totalCounts() const { return total_; }

private:
    uint8_t byteAt(Tick tick) const;
    /// The byte before `tick`, also when it lies in a buffer the DMA finished and the ring has
    /// since reused (the last byte of each buffer is kept for this).
    uint8_t byteBefore(Tick tick) const;

    size_t depth_ = RING_BUFS;
    uint64_t committed_ = 0;
    uint64_t finished_ = 0;
    bool aborted_ = false;
    Tick cut_ = 0;
    bool rec_overflow_ = false;
    size_t rec_bytes_ = 0;
    uint8_t ring_[RING_BUFS][BUF_BYTES] = {};
    StreamCounts snap_[SNAP] = {};  // counts at the start of buffer b, at index b % SNAP
    uint8_t snap_prev_[SNAP] = {};  // last byte before buffer b
    StreamCounts total_{};
    uint8_t prev_byte_ = 0;
    std::vector<uint8_t> rec_store_;
    uint8_t* rec_ = nullptr;
};

}  // namespace vertex::spike
