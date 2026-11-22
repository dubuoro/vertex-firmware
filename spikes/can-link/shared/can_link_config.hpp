// CAN link spike (issue #19): run parameters and pass thresholds shared by both images.
// Throwaway. The bracketed pass values below are the issue's PROPOSALS; they are not
// confirmed. Nothing here is a measured number.
//
// tools/analyze_clock.py reads the CRIT* lines of this file, so a change here reaches the
// analysis without a second edit.
#pragma once

#include <cstdint>

#ifndef CAN_LINK_MODE
#error "CAN_LINK_MODE is not defined: the environment in platformio.ini sets it (1 link, 2 clock, 4 loss)"
#endif

namespace can_link {

// The experiments are numbered as the questions of the issue.
inline constexpr int MODE_LINK = 1;   // question 1
inline constexpr int MODE_CLOCK = 2;  // question 2
inline constexpr int MODE_LOSS = 4;   // question 4
inline constexpr int MODE_STEPS = 5;  // question 3, toolhead only (l3_tool.cpp)
inline constexpr int MODE_STEPS_CAN = 6;  // question 3 over CAN, both boards (l3a_tool.cpp, l3_main.cpp)
inline constexpr int MODE_HOTEND = 7;     // issue #21, toolhead alone, no CAN (hotend_tool.cpp)
inline constexpr int MODE_FAILSAFE = 8;   // issue #26 over CAN, both boards (failsafe_tool.cpp, failsafe_main.cpp)
inline constexpr int MODE_TICKBENCH = 10;  // issue #33, the cost of the tick types, both boards (tickbench_main.cpp, tickbench_tool.cpp)
inline constexpr int MODE_KATAPULT = 9;   // issue #24, main board only: the host side of Katapult (katapult_main.cpp)
inline constexpr int MODE = CAN_LINK_MODE;
static_assert(MODE == MODE_LINK || MODE == MODE_CLOCK || MODE == MODE_LOSS || MODE == MODE_STEPS || MODE == MODE_STEPS_CAN ||
                  MODE == MODE_HOTEND || MODE == MODE_FAILSAFE || MODE == MODE_KATAPULT || MODE == MODE_TICKBENCH,
              "unknown CAN_LINK_MODE");

inline constexpr uint32_t BITRATE_BPS = 1'000'000;

// ---- Fail-safe (issue #26, mode 8) ----------------------------------------------------------
// The toolhead cuts its heater when no frame came for this long (three SYNC periods, state §5).
inline constexpr uint32_t FS_HEATER_LINK_TIMEOUT_MS = 300;
// The cycle is counted in SYNC periods of the main board (100 ms): the main board sends an e-stop at
// FS_MAIN_ESTOP_SEQ, is silent for FS_SILENCE_SYNCS from FS_SILENCE_SEQ, and the toolhead sends its
// own e-stop at FS_TOOL_ESTOP_SEQ, which it reads from the SYNC sequence number.
inline constexpr uint16_t FS_CYCLE_SYNCS = 300;
inline constexpr uint16_t FS_MAIN_ESTOP_SEQ = 50;
inline constexpr uint16_t FS_SILENCE_SEQ = 150;
inline constexpr uint16_t FS_SILENCE_SYNCS = 20;
inline constexpr uint16_t FS_TOOL_ESTOP_SEQ = 250;
// A cut is undone by the test itself after this long, so that the cycle goes on; the product leaves
// ESTOP until a reset (state §5).
inline constexpr uint32_t FS_REARM_MS = 3000;

// ---- Pass criteria of issue #19 (proposed values in brackets) -----------------------------
// 1. Frames both ways for [10 minutes] at the planned load, no lost frame, no bus-off.
inline constexpr uint32_t CRIT1_RUN_S = 600;
inline constexpr uint32_t CRIT1_MAX_LOST_FRAMES = 0;
inline constexpr uint32_t CRIT1_MAX_BUS_OFF = 0;
// 2. Clock offset at most [50 us], jitter at most [20 us], over [10 minutes], on the analyser.
inline constexpr int32_t CRIT2_MAX_OFFSET_US = 50;
inline constexpr int32_t CRIT2_MAX_JITTER_US = 20;
inline constexpr uint32_t CRIT2_DURATION_S = 600;
// 4. After frames stop, the extruder stops within [20 ms]; no stale step when the link returns.
inline constexpr uint32_t CRIT4_STOP_WITHIN_MS = 20;

// ---- L1: link ------------------------------------------------------------------------------
inline constexpr uint32_t L1_PLANNED_FRAMES_PER_S = 1000;  // each way
inline constexpr uint32_t L1_PLANNED_RUN_S = CRIT1_RUN_S;
inline constexpr uint32_t L1_SATURATION_RUN_S = 600;  // main board back to back, lowest priority ID
inline constexpr uint32_t L1_DRAIN_MS = 2500;         // after a phase, before the books are closed
inline constexpr uint32_t L1_STATUS_PERIOD_MS = 1000;  // toolhead status set
// Pause before the explicit bus-off recovery, so the event is visible on the analyser.
inline constexpr uint32_t L1_BUS_OFF_RECOVERY_DELAY_MS = 100;

// ---- L2: clock -----------------------------------------------------------------------------
// Rerun at 10 ms or 1 s by changing the default on the next line and rebuilding main_clock (only
// the main board paces the SYNCs; the toolhead takes whatever arrives). A -D from the command
// line would reach the toolhead image but not the ESP-IDF one, so the line is the way.
#ifndef CAN_LINK_SYNC_PERIOD_MS
#define CAN_LINK_SYNC_PERIOD_MS 100
#endif
inline constexpr uint32_t L2_SYNC_PERIOD_MS = CAN_LINK_SYNC_PERIOD_MS;
inline constexpr uint32_t L2_MARKER_PERIOD_US = 10'000;  // an edge at every multiple of 10 ms
inline constexpr uint32_t L2_MARKER_PULSE_US = 100;      // fixed short pulse
inline constexpr uint32_t L2_MARKERS_AFTER_PAIRS = 4;    // toolhead starts its marker once it has this many pairs
// Constant (ns) added to every offset measurement on the toolhead. Zero until a first analyser
// run shows the mean offset; then set it to remove the fixed part (ISR entry latencies, the
// difference between the two end-of-frame events).
inline constexpr int32_t L2_SYNC_BIAS_NS = 0;
// Estimator (sync_estimator.hpp): alpha-beta filter with gain 1/n for the first n pairs, then
// these divisors. Chosen for a 100 ms period; for 10 ms the rate term is noisier (see README).
inline constexpr int32_t L2_ALPHA_DIV = 8;
inline constexpr int32_t L2_BETA_DIV = 128;
inline constexpr uint32_t L2_LOCK_PAIRS = 16;
inline constexpr int32_t L2_LOCK_RESIDUAL_NS = 5000;  // mean absolute residual under which it reports "locked"
inline constexpr int32_t L2_OUTLIER_NS = 200'000;     // a pair this far off the prediction is dropped once locked
// Consecutive outliers after which the estimator starts over (#50). Not derived from a
// measurement: no run recorded how long outliers last on a healthy link. 8 pairs is 0.8 s at the
// 100 ms period, long enough that a few misordered frames never trigger it, and about 2.4 s
// (with the 16 pairs of lock) before the markers are trusted again.
inline constexpr uint32_t L2_RELOCK_OUTLIERS = 8;

// ---- L4: loss ------------------------------------------------------------------------------
inline constexpr uint32_t L4_RUN_PERIOD_MS = 5;      // "run" frame period
inline constexpr uint32_t L4_TIMEOUT_MS = 20;        // no valid frame for this long: stop and latch
inline constexpr uint32_t L4_RUN_S = 5;              // phase A: frames flowing
inline constexpr uint32_t L4_SILENCE_S = 2;          // phase B: nothing sent
inline constexpr uint32_t L4_NO_RESUME_S = 2;        // phase C: frames again, no resume
inline constexpr uint32_t L4_CYCLES = 3;
inline constexpr uint32_t L4_PULSE_PERIOD_US = 500;  // the stand-in for extruder activity, on PA13
inline constexpr uint32_t L4_PULSE_WIDTH_US = 50;
inline constexpr uint16_t L4_PULSES_PER_RUN = 10;    // 10 per 5 ms at 500 us: the train just keeps up
// The last frame before the silence commands far more pulses than the timeout lets play: any
// that still played after the latch would be a stale pulse.
inline constexpr uint16_t L4_BATCH_BEFORE_LOSS = 100;
inline constexpr uint16_t L4_MAX_PENDING = 250;

static_assert(L4_TIMEOUT_MS > L4_RUN_PERIOD_MS, "a timeout shorter than the frame period latches on every frame");
static_assert(L4_PULSE_WIDTH_US < L4_PULSE_PERIOD_US, "pulse width must fit in the period");
static_assert(L2_MARKER_PULSE_US < L2_MARKER_PERIOD_US, "marker pulse must fit in the period");
static_assert(L2_MARKER_PERIOD_US % 1000 == 0, "marker period is a whole number of milliseconds");

}  // namespace can_link
