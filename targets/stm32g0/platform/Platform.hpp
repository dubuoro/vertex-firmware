#pragma once

// The hal seams of the toolhead on the STM32G0B1 (#75).
#include <atomic>
#include <cstdint>

#include "vertex/core/TickExtender.hpp"
#include "vertex/hal/IBoardReset.hpp"
#include "vertex/hal/IBootloader.hpp"
#include "vertex/hal/IDriverBus.hpp"
#include "vertex/hal/IDriverEnable.hpp"
#include "vertex/hal/IFan.hpp"
#include "vertex/hal/IHeater.hpp"
#include "vertex/hal/IHeaterSensor.hpp"
#include "vertex/hal/ITickSource.hpp"
#include "vertex/hal/IWatchdog.hpp"

namespace vertex::platform
{

constexpr uint32_t SYSTEM_CLOCK_HZ = 64000000; // from the 8 MHz crystal through the PLL

// The vector table of this image, which does not start at the start of the flash (update §2).
// First in main(), before any interrupt is enabled.
void takeVectorTable();

// 64 MHz from the crystal, the 1 ms tick of the HAL and the clock of the FDCAN. IoError if the
// crystal or the PLL does not start.
[[nodiscard]] core::Status initClocks();

// Drives the extruder's enable line to its disabled level, with no object: a failed assertion uses
// it. The pin has to be an output already (ExtruderEnable::init).
void disableExtruderNow();

// Drives the hotend gate low with no object: the interrupt that takes an ESTOP and a failed
// assertion use it.
void heaterOffNow();

// Feeds the independent watchdog with no object: the halt of a failed assertion calls it (ADR
// 0015).
void feedWatchdogNow();

// PD2, the ENN of the extruder driver, active low (hardware §2).
class ExtruderEnable final : public hal::IDriverEnable
{
  public:
    // Makes the pin an output at the disabled level. Registers only, so it runs before the clocks.
    [[nodiscard]] core::Status init();
    void enable() override;
    void disable() override;
    bool enabled() const override { return enabled_.load(std::memory_order_relaxed); }

  private:
    std::atomic<bool> enabled_{false};
};

// PB13, the gate of the hotend heater, high is on; the board pulls it down (hardware §2).
class Heater final : public hal::IHeater
{
  public:
    // Makes the pin an output, low. Registers only, so it runs before the clocks.
    [[nodiscard]] core::Status init();
    void set(bool on) override;
    void off() override;
    bool on() const override { return on_.load(std::memory_order_relaxed); }

  private:
    std::atomic<bool> on_{false};
};

// The two fan outputs (hardware §2) at 100 Hz: PA0 by LPTIM1, PA1 by TIM15, as TIM2, which both
// pins also reach, is the time base.
class Fan final : public hal::IFan
{
  public:
    enum class Pin : uint8_t { Pa0, Pa1 };
    explicit Fan(Pin pin) : pin_(pin) {}
    // Makes the pin an output, low, and starts its timer. After the clocks.
    [[nodiscard]] core::Status init();
    void set(uint8_t duty) override;
    uint8_t duty() const override { return duty_; }

  private:
    Pin pin_;
    uint8_t duty_ = 0;
};

// The hotend thermistor on PA3, channel 3 of ADC1 (hardware §2), one conversion for each read.
class HeaterSensor final : public hal::IHeaterSensor
{
  public:
    [[nodiscard]] core::Status init(); // after initClocks()
    [[nodiscard]] core::Status read(uint16_t& count) override;
#ifdef VERTEX_BENCH
    static constexpr uint16_t FAILED = 5000; // in place of a count: the conversion did not end
    static constexpr uint16_t NONE = 9999;
    uint16_t lastBad() const { return last_bad_; }

  private:
    uint16_t last_bad_ = NONE; // the last read that protection_ takes as a sensor fault or over
#endif
};

// The UART of the extruder driver: USART2 on PA15, one wire, half duplex. PA15 is the RX of the
// peripheral (AF1, DS13560 table 13), so its pins are swapped. No echo comes back.
class DriverBus final : public hal::IDriverBus
{
  public:
    [[nodiscard]] core::Status init(); // after initClocks()
    [[nodiscard]] core::Status transfer(const uint8_t* request, size_t request_length,
                                        uint8_t* reply, size_t reply_length) override;
};

// Lights the status LED or darkens it, with no object: a failed assertion lights it. It shows only
// once the pin is an output (StatusLed::init).
void setStatusLedNow(bool lit);

// The status LED on PA13, lit when high (phase 0 report, L3a). The pin is also SWDIO: once it is an
// output, a probe attaches only under reset (hardware §2).
class StatusLed
{
  public:
    // Leaves it dark. Registers only, so it runs before the clocks.
    [[nodiscard]] core::Status init();
    void set(bool lit);
};

// TIM2 at 2 MHz. now() has to be called at least once each 35.8 minutes (core::TickExtender),
// which the state task does at every pass.
class TickSource final : public hal::ITickSource
{
  public:
    [[nodiscard]] core::Status init(); // after initClocks()
    core::Tick now() const override;

  private:
    mutable core::TickExtender extender_;
};

// The independent watchdog, on the LSI.
class Watchdog final : public hal::IWatchdog
{
  public:
    [[nodiscard]] core::Status start(core::Ticks timeout) override;
    void feed() override;

  private:
    bool started_ = false;
};

class BoardReset final : public hal::IBoardReset
{
  public:
    void reset() override;
};

class Bootloader final : public hal::IBootloader
{
  public:
    void enter() override;
};

// What the last failed assertion left in the RAM that the startup does not clear: it survives a
// reset and not a power cycle.
struct AssertRecord
{
    uint32_t magic; // ASSERT_MAGIC when the other two fields mean something
    uint32_t id;
    uint32_t line;
};

constexpr uint32_t ASSERT_MAGIC = 0x56545841;

extern AssertRecord assert_record;

} // namespace vertex::platform
