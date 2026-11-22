// CAN link spike (issue #19): the wire format both images share. Throwaway.
//
// Classic CAN, 11-bit identifiers, 8-byte payloads at most (the ESP32-S3 TWAI has no FD).
// Multi-byte fields are little-endian: both CPUs (Xtensa LX7, Cortex-M0+) are little-endian,
// so a payload is the struct's bytes copied as they are. The static_assert below is what
// stops that from silently becoming false on a third target.
//
// Identifier order is the arbitration priority (lower wins): time first, then control, then
// the bulk streams. The saturation stream is the lowest priority so the toolhead's own frames
// and its status still win the bus while the main board fills it.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace can_link::wire {

static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "the wire format is little-endian by memcpy");

inline constexpr std::size_t MAX_PAYLOAD = 8;

enum class Id : uint16_t {
    Estop = 0x000,     // either way, #26: the highest priority, DLC 2: EstopPayload
    Sync = 0x001,      // main -> tool, DLC 2: SyncPayload
    FollowUp = 0x002,  // main -> tool: the main board's time of the SYNC's transmit-done
    Control = 0x020,   // main -> tool, L1: phase command
    Run = 0x030,       // main -> tool, L4: commanded pulses
    Resume = 0x031,    // main -> tool, L4: explicit resume
    StepAnchor = 0x040,  // main -> tool, L3a: main time of a virtual previous step, or the end of a run
    StepSeg = 0x041,     // main -> tool, L3a: one segment of steps
    StepBeat = 0x042,    // main -> tool, L3a: heartbeat of a run, keeps the stop deadline from expiring
    LinkMain = 0x100,  // main -> tool, L1 planned load
    LinkTool = 0x101,  // tool -> main, L1 (both runs)
    StatusLink1 = 0x200,
    StatusLink2 = 0x201,
    StatusLink3 = 0x202,
    StatusLink4 = 0x203,
    StatusClock1 = 0x210,
    StatusClock2 = 0x211,
    StatusLoss1 = 0x220,
    StatusLoss2 = 0x221,
    StatusLoss3 = 0x222,
    StatusStep1 = 0x230,
    StatusStep2 = 0x231,
    StatusStep3 = 0x232,
    StatusFs = 0x240,  // tool -> main, #26: the fail-safe counters of the toolhead, once a second
    LinkMainSat = 0x300,  // main -> tool, L1 saturation run, lowest priority
};

constexpr uint16_t raw(Id id) { return static_cast<uint16_t>(id); }

// An e-stop event, either way (#26). It is the highest identifier, so it wins arbitration over any
// other frame; the receiver acts on it in its receive interrupt. It speeds the stop up and nothing
// depends on it: each board also stops alone on silence (L4, and the heater link timeout).
enum class EstopReason : uint8_t { ExternalInput = 1, Watchdog = 2, ThermalFault = 3, Assertion = 4, LinkLoss = 5, Test = 6 };
enum class EstopSource : uint8_t { Main = 1, Tool = 2 };
struct EstopPayload {
    uint8_t reason;  // EstopReason
    uint8_t source;  // EstopSource
};
static_assert(sizeof(EstopPayload) == 2);

// The toolhead's counters of the fail-safe run, once a second, for the main board's console.
struct StatusFs {
    uint16_t estop_rx;      // e-stop frames received
    uint16_t cuts_estop;    // heater cuts made by an e-stop frame
    uint16_t cuts_timeout;  // heater cuts made by the link timeout
    uint8_t heater_on;
    uint8_t estop_tx;       // e-stop frames sent by the toolhead
};
static_assert(sizeof(StatusFs) == 8);

// ---- main -> toolhead ---------------------------------------------------------------------

struct SyncPayload {
    uint16_t seq;
};
static_assert(sizeof(SyncPayload) == 2);

struct FollowUpPayload {
    uint32_t sync_time_us;  // main board GPTimer count (1 us tick) at the SYNC's transmit-done, low 32 bits
    uint16_t seq;           // the SYNC it belongs to
    uint16_t reserved;
};
static_assert(sizeof(FollowUpPayload) == 8);
static_assert(offsetof(FollowUpPayload, sync_time_us) == 0 && offsetof(FollowUpPayload, seq) == 4);

enum class Phase : uint8_t {
    Idle = 0,        // toolhead stops sending data frames, keeps its counters
    Planned = 1,
    Saturation = 2,
    Reset = 3,       // counters and sequence numbers to zero, stops sending
};

struct ControlPayload {
    uint8_t phase;  // Phase
    uint8_t reserved[3];
    uint32_t token;  // increments per phase start, so a repeated command is recognisable
};
static_assert(sizeof(ControlPayload) == 8);

// A sequence-numbered data frame, both directions. The inverse makes corruption of the payload
// visible without relying on the CAN CRC alone.
struct LinkPayload {
    uint32_t seq;
    uint32_t seq_inverse;  // ~seq
};
static_assert(sizeof(LinkPayload) == 8);

struct RunPayload {
    uint32_t seq;
    uint16_t pulses;  // pulses commanded by this frame
    uint16_t reserved;
};
static_assert(sizeof(RunPayload) == 8);

struct ResumePayload {
    uint32_t seq;
    uint32_t reserved;
};
static_assert(sizeof(ResumePayload) == 8);

// ---- L3a: extruder step segments (question 3, option A) --------------------------------------

inline constexpr uint32_t STEP_ANCHOR_END = 0x1;  // flag: the run is over, nothing else follows

// Frames of the heartbeat: 8 bytes, a sequence number and a spare word.
struct StepBeatPayload {
    uint32_t seq;
    uint32_t reserved;
};
static_assert(sizeof(StepBeatPayload) == 8);

// The main board's time (1 us, low 32 bits) of the step before the next segment's first one, so
// that the toolhead can place the segment on its own clock with its estimate of the map.
struct StepAnchorPayload {
    uint32_t main_us;
    uint32_t flags;
};
static_assert(sizeof(StepAnchorPayload) == 8);

// A segment as sim/l3_sim.cpp encodes it: interval 16.12 fixed point (28 bits used), the change of
// the interval per step in 2^-16 tick, the number of steps (12 bits used). The 8 flag bits of the
// model are not used.
struct StepSegPayload {
    uint32_t interval;
    int16_t add;
    uint16_t count;
};
static_assert(sizeof(StepSegPayload) == 8);

// ---- toolhead -> main: L3a status ---------------------------------------------------------------

inline constexpr uint8_t STEP_FLAG_RUNNING = 0x1;
inline constexpr uint8_t STEP_FLAG_LATCHED = 0x2;  // stopped by the deadline, waiting for a RESUME

struct StatusStep1 {
    uint32_t steps;  // steps played since boot
    uint16_t late;   // compares moved ahead of the counter, plus runs that began too late
    uint16_t runs;   // runs finished
};
static_assert(sizeof(StatusStep1) == 8);

struct StatusStep2 {
    uint16_t anchors;          // anchors received
    uint16_t segs;             // segments received
    uint8_t ring_max;          // most entries the step queue held
    uint8_t rx_dropped;        // frames lost to a full receive queue
    uint8_t anchors_dropped;   // anchors that arrived before the estimate was usable
    uint8_t flags;
};
static_assert(sizeof(StatusStep2) == 8);

struct StatusStep3 {
    uint16_t stops;          // stops by the deadline since boot
    uint16_t resumes;        // RESUME frames that cleared a stop
    uint32_t discarded;      // steps queued at a stop and thrown away, never played
};
static_assert(sizeof(StatusStep3) == 8);

// ---- toolhead -> main: L1 status set, once per second ---------------------------------------

enum class BusState : uint8_t { Active = 0, Warning = 1, Passive = 2, BusOff = 3 };

struct StatusLink1 {
    uint32_t rx_frames;  // valid, in-order data frames received from the main board
    uint32_t rx_lost;    // sequence numbers skipped (sum of the gaps)
};
static_assert(sizeof(StatusLink1) == 8);

struct StatusLink2 {
    uint16_t gap_events;
    uint16_t duplicates;
    uint16_t out_of_order;
    uint16_t corrupt;
};
static_assert(sizeof(StatusLink2) == 8);

struct StatusLink3 {
    uint32_t tx_frames;  // sequence numbers the toolhead has issued
    uint8_t tec;         // FDCAN transmit error counter
    uint8_t rec;         // FDCAN receive error counter
    uint8_t bus_state;   // BusState
    uint8_t bus_off_count;
};
static_assert(sizeof(StatusLink3) == 8);

struct StatusLink4 {  // last of the set: its set_seq closes the set
    uint16_t set_seq;
    uint16_t tx_fail;          // data frames the toolhead could not queue (TX FIFO full)
    uint16_t bus_off_last_s;   // toolhead uptime in seconds at the last bus-off
    uint16_t rx_fifo_lost;     // FDCAN "Rx FIFO 0 message lost" events
};
static_assert(sizeof(StatusLink4) == 8);

// ---- toolhead -> main: L2 status ------------------------------------------------------------

inline constexpr uint8_t CLOCK_FLAG_LOCKED = 0x01;
inline constexpr uint8_t CLOCK_FLAG_MARKERS = 0x02;

struct StatusClock1 {
    uint16_t pairs_used;
    uint8_t pairs_dropped;  // saturates at 255
    uint8_t flags;
    int32_t skew_ppb;       // estimated rate of (main time - toolhead time), parts per billion
};
static_assert(sizeof(StatusClock1) == 8);

struct StatusClock2 {
    int32_t offset_us;           // estimated (main time - toolhead time), whole us, low 32 bits (wraps)
    int16_t residual_ns;         // last pair's residual against the prediction, saturated
    uint16_t residual_mean_abs_ns;  // exponential mean of the absolute residual, saturated
};
static_assert(sizeof(StatusClock2) == 8);

// ---- toolhead -> main: L4 status ------------------------------------------------------------

inline constexpr uint8_t LOSS_FLAG_LATCHED = 0x01;
inline constexpr uint8_t LOSS_FLAG_PULSING = 0x02;

struct StatusLoss1 {
    uint16_t stop_count;     // loss latches since boot
    uint16_t resume_count;
    uint16_t ignored_runs;   // run frames that arrived while latched
    uint8_t flags;
    uint8_t reserved;
};
static_assert(sizeof(StatusLoss1) == 8);

struct StatusLoss2 {
    uint32_t pulses_emitted;
    uint32_t runs_received;
};
static_assert(sizeof(StatusLoss2) == 8);

struct StatusLoss3 {
    uint32_t last_stop_gap_us;   // toolhead timer: last valid frame to the latch
    uint32_t pulses_discarded;   // commanded, never played, thrown away at a latch or resume
};
static_assert(sizeof(StatusLoss3) == 8);

// ---- helpers ----------------------------------------------------------------------------------

template <typename T>
inline void pack(const T& value, uint8_t (&out)[MAX_PAYLOAD])
{
    static_assert(std::is_trivially_copyable_v<T> && sizeof(T) <= MAX_PAYLOAD);
    std::memcpy(out, &value, sizeof(T));
}

template <typename T>
inline T unpack(const uint8_t (&in)[MAX_PAYLOAD])
{
    static_assert(std::is_trivially_copyable_v<T> && sizeof(T) <= MAX_PAYLOAD);
    T value;
    std::memcpy(&value, in, sizeof(T));
    return value;
}

}  // namespace can_link::wire
