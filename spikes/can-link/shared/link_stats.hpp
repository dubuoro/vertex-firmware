// CAN link spike (issue #19): sequence accounting, shared by both images. Throwaway.
//
// Every gap is counted where it is seen and reported; nothing is smoothed over. A frame that
// arrives late after its gap was counted is an out-of-order frame, and the gap it caused stays
// in `lost` (so lost - out_of_order is the net loss when reordering happens; on one CAN bus
// with FIFO queues it should not).
#pragma once

#include <cstdint>

namespace can_link {

struct SeqTracker {
    bool have_first = false;
    uint32_t expected = 0;
    uint32_t received = 0;     // frames accepted as in order or after a gap
    uint32_t lost = 0;         // sequence numbers skipped
    uint32_t gap_events = 0;
    uint32_t duplicates = 0;
    uint32_t out_of_order = 0;
    uint32_t corrupt = 0;      // payload check failed; not part of the sequence

    void onCorrupt() { ++corrupt; }

    void onFrame(uint32_t seq)
    {
        if (!have_first) {
            have_first = true;
            expected = seq + 1U;
            ++received;
            return;
        }
        const int32_t d = static_cast<int32_t>(seq - expected);
        if (d == 0) {
            ++received;
            ++expected;
        } else if (d > 0) {
            lost += static_cast<uint32_t>(d);
            ++gap_events;
            ++received;
            expected = seq + 1U;
        } else if (d == -1) {
            ++duplicates;
        } else {
            ++out_of_order;
        }
    }
};

inline uint16_t saturate16(uint32_t v) { return v > 0xFFFFU ? 0xFFFFU : static_cast<uint16_t>(v); }
inline uint8_t saturate8(uint32_t v) { return v > 0xFFU ? 0xFFU : static_cast<uint8_t>(v); }

}  // namespace can_link
