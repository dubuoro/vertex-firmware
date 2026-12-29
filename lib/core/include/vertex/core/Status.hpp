#pragma once

#include <cstdint>

// A build system that appends its own -std wins over the project's without a word, as ESP-IDF did.
static_assert(__cplusplus == 201703L, "the project is C++17 (conventions §2)");

namespace vertex::core
{

// One project-wide result (conventions §3). Each out-of-range configuration field has its own
// value, so a refused configuration names what is wrong (configuration §3).
enum class Status : uint8_t {
    Ok,
    Rejected,    // an event that the state table does not accept (state §3)
    SkewRange,   // a clock skew beyond what a crystal can have (time §3)
    BlobMagic,   // a persisted blob that is not ours (configuration §2)
    BlobVersion, // a persisted blob of another format version
    BlobSize,    // a persisted blob of this version whose payload size is not this layout's
    BlobCrc,     // a persisted blob that was damaged or cut short
    NoValidCopy, // neither copy of a persisted blob is valid
    StepsPerMmRange,
    TravelLimitsRange,
    SpeedRange,
    AccelRange,
    CurrentRange,
    HomingSpeedRange,
    HomingRetractRange,
    ThermistorBetaRange,
    ThermistorR25Range,
    PidRange,
    BedMaxTempRange,
    FanRange,
    TxFull,            // a CAN frame that the transmit queue cannot take now (hal ICanBus)
    BusOff,            // a CAN operation refused because the controller is bus-off
    AlreadyStarted,    // a watchdog that is already running (hal IWatchdog)
    ParseError,        // a G-code line that is malformed (gcode)
    Unsupported,       // a G-code line that is well formed and not in the supported subset
    VersionMismatch,   // the other board runs another firmware build (link §2)
    DriverReply,       // a stepper driver reply that is malformed or has a bad CRC (proto Tmc2209)
    DriverMismatch,    // a driver that did not take a write, or reads back another value
    IoError,           // a hardware access that failed (hal IBlobStore)
    NotHomed,          // a move of an axis whose position is not known
    DriverReset,       // a stepper driver that restarted or shut down since it was set up
    HomingFailed,      // a homing whose switch was not found, or stayed pressed after the back-off
    ToolheadLinkDown,  // a move with no toolhead answering (link §3)
    ToolheadEstop,     // a move with the toolhead latched
    ToolheadError,     // a move with the toolhead in ERROR
    ToolheadNotSynced, // a move with E before the toolhead holds the time map (time §3)
    HotendTargetRange, // a hotend target over the highest accepted (ADR 0031)
    BedTargetRange,    // a bed target over the highest accepted
    ProbeStepRange,    // a step down near the bed longer than a probing by hand takes
    NoMesh,            // a line about the bed mesh with none probed or stored
    Pending,           // work done in steps that has more to do
};

} // namespace vertex::core
