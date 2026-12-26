#pragma once

#include <cstdint>

#include "vertex/core/Tick.hpp"

// The protection of a heater (safety §2): from the raw count of its sensor and its target, whether
// it has to be cut. It drives nothing: the board that owns the heater stops on a fault.
namespace vertex::thermal
{

enum class Fault : uint8_t {
    None,
    Sensor,   // open or short
    OverTemp, // over the limit, heating or not
    Runaway,  // does not warm, or left its target
};

// An NTC to ground with a pull-up to the reference of the ADC.
struct Thermistor
{
    float beta;
    float r25_ohm;
    float pullup_ohm;
};

// hardware §2: 100 kOhm B3950 with 4.7 kOhm.
constexpr Thermistor HOTEND_THERMISTOR{3950.0f, 100000.0f, 4700.0f};

struct Limits
{
    uint16_t over_count = 255;           // at or under: 255 degC and over
    uint16_t open_count = 4076;          // at or over: no sensor
    uint16_t short_count = 20;           // at or under: no real sensor reads this
    float rise_c = 2.0f;                 // the gain asked for in each rise_period while heating
    float band_c = 5.0f;                 // how far under the target still counts as there
    float drift_limit_cs = 120.0f;       // degC s under the band, once it was reached
    core::Ticks rise_period{40'000'000}; // 20 s
    Thermistor thermistor = HOTEND_THERMISTOR;
};

// 12 bits. For counts 1 to 4094.
float celsius(uint16_t count, const Thermistor& thermistor = HOTEND_THERMISTOR);
// The nearest count at a temperature.
uint16_t countAt(float temp_c, const Thermistor& thermistor);
// The protection of the bed (safety §2). `open_count` is a temperature no room has: the ADC of the
// main board saturates under the count of an open hotend sensor.
Limits bedLimits(const Thermistor& thermistor, float max_temp_c);

class HeaterProtection
{
  public:
    explicit HeaterProtection(const Limits& limits) : limits_(limits) {}

    // One reading. A target of 0 is off. The first fault found is returned.
    Fault sample(uint16_t count, float target_c, core::Tick now);
    float temperatureC() const { return temperature_c_; }

  private:
    Limits limits_;
    float temperature_c_ = 0.0f;
    float target_c_ = 0.0f;
    bool reached_ = false;
    float rise_from_c_ = 0.0f;
    core::Tick rise_since_{};
    float drift_cs_ = 0.0f;
    core::Tick last_{};
};

} // namespace vertex::thermal
