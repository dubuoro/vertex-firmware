#pragma once

#include <cstdint>

#include "vertex/core/EstopLatch.hpp"
#include "vertex/core/State.hpp"
#include "vertex/core/Tick.hpp"
#include "vertex/hal/ICanBus.hpp"

namespace vertex::proto
{

// The frames the two boards exchange outside the extruder stream (link §1). One identifier for
// each message and each direction, in order of arbitration priority: a lower value wins the bus.
enum class MessageId : uint16_t {
    Estop = 0x001,
    Reset = 0x002,
    Sync = 0x003,
    FollowUp = 0x004,
    Resume = 0x005, // the extruder stream (extrusion section 2), below SYNC and FOLLOW_UP
    StepAnchor = 0x006,
    StepSegment = 0x007,
    StepBeat = 0x008,
    StreamStopped = 0x009, // toolhead to main board (extrusion section 4)
    MainBoot = 0x00F,      // the main board is starting: before each HELLO_MAIN in INIT (#259)
    HelloMain = 0x010,
    HelloToolhead = 0x011,
    Driver = 0x012,    // main board to toolhead: the setup of the extruder driver
    Fan = 0x013,       // main board to toolhead: the part cooler
    Heat = 0x014,      // main board to toolhead: the target of the hotend and its gains (ADR 0031)
    Temp = 0x015,      // toolhead to main board: the temperature of the hotend and its duty
    PidResult = 0x016, // toolhead to main board: the gains a calibration found
    ToolheadDropped = 0x020,
    BootRequest = 0x3F0, // the admin identifier of Katapult (update section 2)
};

enum class MessageType : uint8_t {
    Unknown,
    Estop,
    Reset,
    Sync,
    FollowUp,
    Resume,
    StepAnchor,
    StepSegment,
    StepBeat,
    StreamStopped,
    HelloMain,
    HelloToolhead,
    ToolheadDropped,
    Driver,
    BootRequest,
    MainBoot,
    Fan,
    Heat,
    Temp,
    PidResult,
};

// The SYNC period: also the heartbeat of the link (state §5).
inline constexpr core::Ticks SYNC_PERIOD(200'000); // 100 ms
// Three periods without the other board's frame: the link is down (link section 3).
inline constexpr core::Ticks LINK_TIMEOUT(600'000);

constexpr hal::CanFrame makeEstop(core::EstopReason reason)
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(MessageId::Estop);
    f.dlc = 1;
    f.data[0] = static_cast<uint8_t>(reason);
    return f;
}

constexpr hal::CanFrame makeReset()
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(MessageId::Reset);
    return f;
}

constexpr hal::CanFrame makeMainBoot()
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(MessageId::MainBoot);
    return f;
}

// The "reboot" of the admin frames of Katapult, with no UUID: there is one toolhead.
constexpr uint8_t BOOT_REQUEST_COMMAND = 0x02;

constexpr hal::CanFrame makeBootRequest()
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(MessageId::BootRequest);
    f.dlc = 1;
    f.data[0] = BOOT_REQUEST_COMMAND;
    return f;
}

// A 32-bit word, little-endian, and the number of the SYNC it goes with.
constexpr hal::CanFrame makeTimed(MessageId id, uint32_t word, uint8_t seq)
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(id);
    f.dlc = 5;
    for (uint8_t i = 0; i < 4; ++i) {
        f.data[i] = static_cast<uint8_t>((word >> (8U * i)) & 0xFFU);
    }
    f.data[4] = seq;
    return f;
}

// The low 32 bits of the main board's time, the heartbeat of the link and the first half of a
// pair for the time map (time §3).
constexpr hal::CanFrame makeSync(core::Tick main_time, uint8_t seq = 0)
{
    return makeTimed(MessageId::Sync, static_cast<uint32_t>(main_time.count() & 0xFFFF'FFFFU), seq);
}

// The second half: the main board's tick at the transmit-done of the SYNC of this number.
constexpr hal::CanFrame makeFollowUp(uint32_t tx_tick, uint8_t seq)
{
    return makeTimed(MessageId::FollowUp, tx_tick, seq);
}

// A stretch of extruder steps: the interval to its first step in ticks, 16.12 fixed point, the
// change of the interval per step in 2^(shift - 16) tick, and the number of steps. The shift is
// what an acceleration needs: in 2^-16 tick alone the change is at most half a tick a step.
struct Segment
{
    uint32_t interval = 0; // 28 bits
    int16_t add = 0;
    uint16_t count = 0; // 1 to MAX_SEGMENT_STEPS
    bool reverse = false;
    uint8_t shift = 0; // 0 to MAX_ADD_SHIFT
};
inline constexpr uint8_t MAX_ADD_SHIFT = 15;
constexpr uint32_t INTERVAL_MASK = 0x0FFF'FFFF; // the shift takes the four bits above
inline constexpr uint16_t MAX_SEGMENT_STEPS = 4095;
constexpr uint16_t SEGMENT_REVERSE = 0x8000; // of the count field
constexpr uint8_t ANCHOR_END = 0x01;         // the run is over, nothing follows

constexpr hal::CanFrame makeResume()
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(MessageId::Resume);
    return f;
}

constexpr hal::CanFrame makeStepBeat()
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(MessageId::StepBeat);
    return f;
}

// The low 32 bits of the main board tick of a virtual previous step.
constexpr hal::CanFrame makeStepAnchor(uint32_t main_tick, bool end)
{
    return makeTimed(MessageId::StepAnchor, main_tick, end ? ANCHOR_END : 0U);
}

constexpr hal::CanFrame makeStepSegment(const Segment& s)
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(MessageId::StepSegment);
    f.dlc = 8;
    const uint16_t add = static_cast<uint16_t>(s.add);
    const uint16_t count =
        static_cast<uint16_t>(s.count | (s.reverse ? SEGMENT_REVERSE : uint16_t{0}));
    const uint32_t word = (s.interval & INTERVAL_MASK) | (static_cast<uint32_t>(s.shift) << 28U);
    for (uint8_t i = 0; i < 4; ++i) {
        f.data[i] = static_cast<uint8_t>((word >> (8U * i)) & 0xFFU);
    }
    f.data[4] = static_cast<uint8_t>(add & 0xFFU);
    f.data[5] = static_cast<uint8_t>(add >> 8U);
    f.data[6] = static_cast<uint8_t>(count & 0xFFU);
    f.data[7] = static_cast<uint8_t>(count >> 8U);
    return f;
}

// Why the toolhead stopped the extruder with the link up (extrusion §4). An e-stop and a reset are
// reported already and have no reason here.
enum class StreamStop : uint8_t {
    Deadline = 1,
    LateStep,
    QueueFull,
    MapNotLocked,
    NoDriver,
    DriverLost
};

constexpr hal::CanFrame makeStreamStopped(StreamStop reason)
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(MessageId::StreamStopped);
    f.dlc = 1;
    f.data[0] = static_cast<uint8_t>(reason);
    return f;
}

// The currents of the configuration of the main board, in mA RMS, and whether its drivers are
// enabled: what the toolhead needs for the extruder driver.
constexpr hal::CanFrame makeDriver(uint16_t run_ma, uint16_t hold_ma, bool enabled)
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(MessageId::Driver);
    f.dlc = 5;
    f.data[0] = static_cast<uint8_t>(run_ma & 0xFFU);
    f.data[1] = static_cast<uint8_t>(run_ma >> 8U);
    f.data[2] = static_cast<uint8_t>(hold_ma & 0xFFU);
    f.data[3] = static_cast<uint8_t>(hold_ma >> 8U);
    f.data[4] = enabled ? 1U : 0U;
    return f;
}

// The part cooler: the duty now, of 255, and the two values of the configuration the toolhead
// starts it with.
constexpr hal::CanFrame makeFan(uint8_t duty, uint8_t min_duty, uint16_t kick_ms)
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(MessageId::Fan);
    f.dlc = 4;
    f.data[0] = duty;
    f.data[1] = min_duty;
    f.data[2] = static_cast<uint8_t>(kick_ms & 0xFFU);
    f.data[3] = static_cast<uint8_t>(kick_ms >> 8U);
    return f;
}

constexpr uint8_t fanDuty(const hal::CanFrame& f)
{
    return f.data[0];
}

constexpr uint8_t fanMinDuty(const hal::CanFrame& f)
{
    return f.data[1];
}

constexpr uint16_t fanKickMs(const hal::CanFrame& f)
{
    return static_cast<uint16_t>(f.data[2] | (static_cast<uint16_t>(f.data[3]) << 8U));
}

// The hotend: its target in degC, 0 for off, and Kp, Ki and Kd in steps of 1/64, which holds the
// most the configuration accepts.
inline constexpr float HEAT_GAIN_STEPS = 64.0f;
inline constexpr uint8_t MAX_HEAT_C = 245; // the highest target of the hotend

// `calibrate` asks the toolhead to tune at this target instead of holding it.
constexpr hal::CanFrame makeHeat(uint8_t celsius, float kp, float ki, float kd,
                                 bool calibrate = false)
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(MessageId::Heat);
    f.dlc = 8;
    f.data[0] = celsius;
    f.data[7] = calibrate ? 1 : 0;
    const float gains[] = {kp, ki, kd};
    for (uint8_t i = 0; i < 3; ++i) {
        const auto raw = static_cast<uint16_t>(gains[i] * HEAT_GAIN_STEPS + 0.5f);
        f.data[1U + 2U * i] = static_cast<uint8_t>(raw & 0xFFU);
        f.data[2U + 2U * i] = static_cast<uint8_t>(raw >> 8U);
    }
    return f;
}

constexpr bool heatCalibrate(const hal::CanFrame& f)
{
    return (f.data[7] & 1U) != 0;
}

constexpr uint8_t heatCelsius(const hal::CanFrame& f)
{
    return f.data[0];
}

constexpr float heatGain(const hal::CanFrame& f, uint8_t i)
{
    const auto raw = static_cast<uint16_t>(f.data[1U + 2U * i] | (f.data[2U + 2U * i] << 8U));
    return static_cast<float>(raw) / HEAT_GAIN_STEPS;
}
constexpr float heatKp(const hal::CanFrame& f)
{
    return heatGain(f, 0);
}
constexpr float heatKi(const hal::CanFrame& f)
{
    return heatGain(f, 1);
}
constexpr float heatKd(const hal::CanFrame& f)
{
    return heatGain(f, 2);
}

// The gains of a calibration of the hotend, in the steps of HEAT. One that does not fit is held at
// the highest, which is over what the configuration takes.
constexpr hal::CanFrame makePidResult(float kp, float ki, float kd)
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(MessageId::PidResult);
    f.dlc = 6;
    const float gains[] = {kp, ki, kd};
    for (uint8_t i = 0; i < 3; ++i) {
        const float steps = gains[i] * HEAT_GAIN_STEPS + 0.5f;
        const auto raw = static_cast<uint16_t>(steps < 65535.0f ? steps : 65535.0f);
        f.data[2U * i] = static_cast<uint8_t>(raw & 0xFFU);
        f.data[1U + 2U * i] = static_cast<uint8_t>(raw >> 8U);
    }
    return f;
}

constexpr float pidResultGain(const hal::CanFrame& f, uint8_t i)
{
    const auto raw = static_cast<uint16_t>(f.data[2U * i] | (f.data[1U + 2U * i] << 8U));
    return static_cast<float>(raw) / HEAT_GAIN_STEPS;
}

// The hotend as the toolhead reads it: the temperature in steps of 0.1 degC and the duty of the
// heater, of 255.
constexpr hal::CanFrame makeTemp(float celsius, uint8_t duty)
{
    const auto tenths = static_cast<uint16_t>(
        static_cast<int16_t>(celsius * 10.0f + (celsius < 0.0f ? -0.5f : 0.5f)));
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(MessageId::Temp);
    f.dlc = 3;
    f.data[0] = static_cast<uint8_t>(tenths & 0xFFU);
    f.data[1] = static_cast<uint8_t>(tenths >> 8U);
    f.data[2] = duty;
    return f;
}

constexpr float tempCelsius(const hal::CanFrame& f)
{
    const auto tenths = static_cast<int16_t>(f.data[0] | (f.data[1] << 8U));
    return static_cast<float>(tenths) / 10.0f;
}

constexpr uint8_t tempDuty(const hal::CanFrame& f)
{
    return f.data[2];
}

// The version handshake (link §2): each board sends the identifier of its firmware build, and
// only equal identifiers go on. This is the form of the main board's hello.
constexpr hal::CanFrame makeHello(MessageId id, uint32_t firmware_version)
{
    hal::CanFrame f;
    f.id = static_cast<uint32_t>(id);
    f.dlc = 4;
    for (uint8_t i = 0; i < 4; ++i) {
        f.data[i] = static_cast<uint8_t>((firmware_version >> (8U * i)) & 0xFFU);
    }
    return f;
}

// The answer of the toolhead: the same four bytes and the top-level state of the toolhead (link
// §2), so that the main board tells a toolhead in ESTOP from one that is ready (#98).
constexpr uint8_t HELLO_SYNCED = 0x80; // of the state byte: the time map is locked

constexpr hal::CanFrame makeHelloToolhead(uint32_t firmware_version, core::TopState state,
                                          bool synced = false)
{
    hal::CanFrame f = makeHello(MessageId::HelloToolhead, firmware_version);
    f.dlc = 5;
    f.data[4] = static_cast<uint8_t>(static_cast<uint8_t>(state) | (synced ? HELLO_SYNCED : 0U));
    return f;
}

// The frames the receive ring of the toolhead refused since boot (#110), little-endian.
constexpr hal::CanFrame makeToolheadDropped(uint32_t dropped)
{
    return makeHello(MessageId::ToolheadDropped, dropped); // the same four bytes
}

// For an interrupt that sets the latch on an ESTOP before the frame reaches the state task (state
// §4). A comparison and no switch, so that it compiles to no table in flash.
constexpr bool isEstop(const hal::CanFrame& f)
{
    return f.id == static_cast<uint32_t>(MessageId::Estop) && f.dlc == 1;
}

// The type of a frame, by identifier and length: a frame of the right identifier and the wrong
// length is Unknown, not a shorter message.
constexpr MessageType classify(const hal::CanFrame& f)
{
    switch (f.id) {
    case static_cast<uint32_t>(MessageId::Estop):
        return isEstop(f) ? MessageType::Estop : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::Reset):
        return f.dlc == 0 ? MessageType::Reset : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::Sync):
        return f.dlc == 5 ? MessageType::Sync : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::FollowUp):
        return f.dlc == 5 ? MessageType::FollowUp : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::Resume):
        return f.dlc == 0 ? MessageType::Resume : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::StepAnchor):
        return f.dlc == 5 ? MessageType::StepAnchor : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::StepSegment):
        return f.dlc == 8 ? MessageType::StepSegment : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::StepBeat):
        return f.dlc == 0 ? MessageType::StepBeat : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::StreamStopped):
        return f.dlc == 1 && f.data[0] >= static_cast<uint8_t>(StreamStop::Deadline) &&
                       f.data[0] <= static_cast<uint8_t>(StreamStop::DriverLost)
                   ? MessageType::StreamStopped
                   : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::MainBoot):
        return f.dlc == 0 ? MessageType::MainBoot : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::HelloMain):
        return f.dlc == 4 ? MessageType::HelloMain : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::HelloToolhead):
        return f.dlc == 5 &&
                       (f.data[4] & ~HELLO_SYNCED) <= static_cast<uint8_t>(core::TopState::Estop)
                   ? MessageType::HelloToolhead
                   : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::ToolheadDropped):
        return f.dlc == 4 ? MessageType::ToolheadDropped : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::Driver):
        return f.dlc == 5 && f.data[4] <= 1U ? MessageType::Driver : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::Fan):
        return f.dlc == 4 ? MessageType::Fan : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::Heat):
        return f.dlc == 8 ? MessageType::Heat : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::PidResult):
        return f.dlc == 6 ? MessageType::PidResult : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::Temp):
        return f.dlc == 3 ? MessageType::Temp : MessageType::Unknown;
    case static_cast<uint32_t>(MessageId::BootRequest):
        return f.dlc == 1 && f.data[0] == BOOT_REQUEST_COMMAND ? MessageType::BootRequest
                                                               : MessageType::Unknown;
    default:
        return MessageType::Unknown;
    }
}

// Of a frame that classify() took for a toolhead hello.
constexpr core::TopState helloState(const hal::CanFrame& f)
{
    return static_cast<core::TopState>(f.data[4] & ~HELLO_SYNCED);
}

constexpr bool helloSynced(const hal::CanFrame& f)
{
    return (f.data[4] & HELLO_SYNCED) != 0U;
}

constexpr uint32_t helloVersion(const hal::CanFrame& f)
{
    return static_cast<uint32_t>(f.data[0]) | (static_cast<uint32_t>(f.data[1]) << 8U) |
           (static_cast<uint32_t>(f.data[2]) << 16U) | (static_cast<uint32_t>(f.data[3]) << 24U);
}

// Of frames that classify() took for a SYNC and a FOLLOW_UP.
constexpr uint8_t syncSeq(const hal::CanFrame& f)
{
    return f.data[4];
}
constexpr uint8_t followUpSeq(const hal::CanFrame& f)
{
    return f.data[4];
}
constexpr uint32_t followUpTick(const hal::CanFrame& f)
{
    return helloVersion(f);
}

// Of a frame that classify() took for the setup of the extruder driver.
constexpr uint16_t driverRunMa(const hal::CanFrame& f)
{
    return static_cast<uint16_t>(f.data[0] | (f.data[1] << 8U));
}
constexpr uint16_t driverHoldMa(const hal::CanFrame& f)
{
    return static_cast<uint16_t>(f.data[2] | (f.data[3] << 8U));
}
constexpr bool driverEnabled(const hal::CanFrame& f)
{
    return f.data[4] != 0;
}

// Of a frame that classify() took for a stop of the stream.
constexpr StreamStop streamStopOf(const hal::CanFrame& f)
{
    return static_cast<StreamStop>(f.data[0]);
}

// Of a frame that classify() took for an anchor.
constexpr uint32_t anchorTick(const hal::CanFrame& f)
{
    return helloVersion(f);
}
constexpr bool anchorEnd(const hal::CanFrame& f)
{
    return (f.data[4] & ANCHOR_END) != 0U;
}

// Of a frame that classify() took for a segment.
constexpr Segment segmentOf(const hal::CanFrame& f)
{
    const uint16_t count = static_cast<uint16_t>(f.data[6] | (f.data[7] << 8U));
    Segment s;
    s.interval = helloVersion(f) & INTERVAL_MASK;
    s.shift = static_cast<uint8_t>(helloVersion(f) >> 28U);
    s.add = static_cast<int16_t>(static_cast<uint16_t>(f.data[4] | (f.data[5] << 8U)));
    s.count = static_cast<uint16_t>(count & ~SEGMENT_REVERSE);
    s.reverse = (count & SEGMENT_REVERSE) != 0U;
    return s;
}

// Of a frame that classify() took for the count of the toolhead.
constexpr uint32_t droppedCount(const hal::CanFrame& f)
{
    return helloVersion(f);
}

} // namespace vertex::proto
