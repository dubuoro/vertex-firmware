#pragma once

#include <cstdint>

namespace vertex::core
{

// One project-wide result (conventions §3). Each out-of-range configuration field has its own
// value, so a refused configuration names what is wrong (configuration §3).
enum class Status : uint8_t {
    Ok,
    Rejected,  // an event that the state table does not accept (state §3)
    SkewRange, // a clock skew beyond what a crystal can have (time §3)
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
};

} // namespace vertex::core
