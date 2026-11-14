#include "ring_sink.h"

#include <cstring>

namespace vertex::spike
{

namespace
{
void scanByte(uint8_t byte, uint8_t prev, StreamCounts& c)
{
    const uint8_t rising = static_cast<uint8_t>(byte & ~prev & 0x07U);
    for (int a = 0; a < AXES; ++a) {
        if ((rising >> static_cast<unsigned>(a)) & 1U) {
            ++c.edges[a];
            c.pos[a] += ((byte >> static_cast<unsigned>(DIR_SHIFT + a)) & 1U) != 0 ? 1 : -1;
        }
    }
}
}  // namespace

void RingSink::init(size_t depth)
{
    depth_ = depth > RING_BUFS ? RING_BUFS : depth;
    committed_ = 0;
    finished_ = 0;
    aborted_ = false;
    cut_ = 0;
    rec_overflow_ = false;
    rec_bytes_ = 0;
    total_ = StreamCounts{};
    prev_byte_ = 0;
    // Host only: 64 MB per sink, taken once, so two sinks never share a recording (#57).
    if (rec_store_.size() != RECORD_CAP) {
        rec_store_.resize(RECORD_CAP);
    }
    rec_ = rec_store_.data();
    snap_[0] = StreamCounts{};
    snap_prev_[0] = 0;
}

void RingSink::commit(const uint8_t* data, size_t n)
{
    if (aborted_ || n != BUF_BYTES) {
        return;
    }
    const size_t slot = static_cast<size_t>(committed_ % RING_BUFS);
    std::memcpy(ring_[slot], data, n);
    if (rec_bytes_ + n <= RECORD_CAP) {
        std::memcpy(rec_ + rec_bytes_, data, n);
        rec_bytes_ += n;
    } else {
        rec_overflow_ = true;
    }
    snap_[committed_ % SNAP] = total_;
    snap_prev_[committed_ % SNAP] = prev_byte_;
    for (size_t i = 0; i < n; ++i) {
        scanByte(data[i], prev_byte_, total_);
        prev_byte_ = data[i];
    }
    ++committed_;
}

bool RingSink::countsAt(Tick tick, StreamCounts& out) const
{
    const uint64_t b = tick / BUF_BYTES;
    const size_t off = static_cast<size_t>(tick % BUF_BYTES);
    if (b >= committed_) {
        if (b == committed_ && off == 0) {
            out = total_;
            return true;
        }
        return false;
    }
    if (committed_ - b > RING_BUFS) {
        return false;  // the slot has been reused
    }
    out = snap_[b % SNAP];
    uint8_t prev = snap_prev_[b % SNAP];
    const uint8_t* data = ring_[b % RING_BUFS];
    for (size_t i = 0; i < off; ++i) {
        scanByte(data[i], prev, out);
        prev = data[i];
    }
    return true;
}

uint8_t RingSink::byteAt(Tick tick) const
{
    return ring_[(tick / BUF_BYTES) % RING_BUFS][tick % BUF_BYTES];
}

uint8_t RingSink::byteBefore(Tick tick) const
{
    if (tick == 0) {
        return 0;
    }
    if (tick % BUF_BYTES != 0) {
        return byteAt(tick - 1);
    }
    const uint64_t b = tick / BUF_BYTES;
    return b < committed_ ? snap_prev_[b % SNAP] : prev_byte_;
}

Tick RingSink::abortAt(Tick at_tick)
{
    Tick c = at_tick < playedTick() ? playedTick() : at_tick;
    const Tick end = committedTick();
    if (c > end) {
        c = end;
    }
    // A cut is valid when the byte before it has no STEP lane high.
    while (c < end && (byteBefore(c) & 0x07U) != 0) {
        ++c;
    }
    // At the end of the committed data the rest of a pulse in progress was never emitted: cut
    // before the pulse instead. shortcut: if the DMA has finished everything and the last byte
    // still has STEP high (an underrun), there is nothing to cut back to; that is not modelled.
    while (c > playedTick() && (byteBefore(c) & 0x07U) != 0) {
        --c;
    }
    aborted_ = true;
    cut_ = c;
    if (rec_bytes_ > c) {
        rec_bytes_ = static_cast<size_t>(c);
    }
    // The totals follow the cut.
    StreamCounts cut;
    if (c == end) {
        cut = total_;
    } else {
        (void)countsAt(c, cut);
    }
    total_ = cut;
    return c;
}

Tick RingSink::restart()
{
    if (!aborted_) {
        return committedTick();
    }
    const uint64_t b = cut_ / BUF_BYTES;
    const size_t off = static_cast<size_t>(cut_ % BUF_BYTES);
    prev_byte_ = byteBefore(cut_);  // STEP is low there, by the abort rule
    if (off != 0) {
        const size_t pad = BUF_BYTES - off;
        std::memset(&ring_[b % RING_BUFS][off], prev_byte_, pad);
        if (rec_bytes_ + pad <= RECORD_CAP) {
            std::memset(rec_ + rec_bytes_, prev_byte_, pad);
            rec_bytes_ += pad;
        } else {
            rec_overflow_ = true;
        }
    }
    committed_ = off != 0 ? b + 1 : b;
    aborted_ = false;
    return committed_ * BUF_BYTES;
}

}  // namespace vertex::spike
