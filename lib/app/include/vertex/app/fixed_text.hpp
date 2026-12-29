#pragma once

#include <cstdint>

#include "vertex/core/Status.hpp"

namespace vertex::app
{

// Copies `text` without its end; returns where the next one goes.
inline char* add(char* at, const char* text)
{
    while (*text != '\0') {
        *at++ = *text++;
    }
    return at;
}

// `value` with `decimals` places and at least one digit before the point; returns the end.
inline char* writeFixed(char* at, float value, uint8_t decimals)
{
    float scale = 1.0F;
    for (uint8_t i = 0; i < decimals; ++i) {
        scale *= 10.0F;
    }
    // Clamped: a G92 may name any number, and the cast below must hold it.
    float magnitude = value < 0.0F ? -value : value;
    magnitude = magnitude < 1.0e6F ? magnitude : 1.0e6F;
    const uint32_t scaled = static_cast<uint32_t>(magnitude * scale + 0.5F);
    if (value < 0.0F && scaled != 0) {
        *at++ = '-';
    }
    char digits[10];
    uint8_t count = 0;
    for (uint32_t rest = scaled; count < decimals + 1U || rest != 0; rest /= 10) {
        digits[count++] = static_cast<char>('0' + rest % 10);
    }
    while (count > 0) {
        if (count == decimals) {
            *at++ = '.';
        }
        *at++ = digits[--count];
    }
    return at;
}

// What a console is told of a refusal (gcode §2).
inline const char* errorText(core::Status status)
{
    switch (status) {
    case core::Status::ParseError:
        return "!! parse";
    case core::Status::Unsupported:
        return "!! unsupported";
    case core::Status::Rejected:
        return "!! rejected";
    case core::Status::TravelLimitsRange:
        return "!! travel";
    case core::Status::NotHomed:
        return "!! not homed";
    case core::Status::ProbeStepRange:
        return "!! descent over 0.2 mm";
    case core::Status::NoMesh:
        return "!! no bed mesh";
    case core::Status::HomingFailed:
        return "!! homing";
    case core::Status::ToolheadLinkDown:
        return "!! toolhead link down";
    case core::Status::HotendTargetRange:
        return "!! hotend target over 245";
    case core::Status::BedTargetRange:
        return "!! bed target too high";
    case core::Status::ToolheadEstop:
        return "!! toolhead in estop";
    case core::Status::ToolheadError:
        return "!! toolhead in error";
    case core::Status::ToolheadNotSynced:
        return "!! toolhead not synced";
    case core::Status::IoError:
    case core::Status::DriverReply:
    case core::Status::DriverMismatch:
    case core::Status::DriverReset:
        return "!! driver";
    case core::Status::SpeedRange:
        return "!! speed";
    default:
        return "!! error";
    }
}

} // namespace vertex::app
