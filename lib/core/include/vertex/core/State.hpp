#pragma once

#include <cstdint>

namespace vertex::core
{

// Top-level states and facets of one board (state §1, §2).
enum class TopState : uint8_t {
    Init,
    Idle,
    Active,
    Error,
    Estop,
};

enum class Event : uint8_t {
    InitOk,
    InitFail,
    Start,
    Done,
    Fault,
    Clear,
    Estop,
};

enum class Activity : uint8_t {
    None,
    Homing,
    Probing,
    Moving,
    Job,
};

enum class JobState : uint8_t {
    None,
    Running,
    Paused,
};

// How the last job ended; None before one ends and while one runs.
enum class JobResult : uint8_t {
    None,
    Complete,
    Cancelled,
    Error,
};

enum class HeaterState : uint8_t {
    Off,
    Heating,
    Holding,
    Autotuning,
};

enum class LinkState : uint8_t {
    Down,
    Up,
};

constexpr uint8_t TOP_STATE_COUNT = 5;
constexpr uint8_t EVENT_COUNT = 7;
constexpr uint8_t HEATER_COUNT = 2; // bed and hotend

struct Facets
{
    Activity activity = Activity::None;
    uint8_t homed_mask = 0;
    JobState job = JobState::None;
    HeaterState heaters[HEATER_COUNT] = {HeaterState::Off, HeaterState::Off};
};

} // namespace vertex::core
