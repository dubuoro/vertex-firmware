#pragma once

// The hal seams of the main board on ESP-IDF (#74).
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_partition.h"

#include "driver/gptimer.h"
#include "vertex/core/EstopLatch.hpp"
#include "vertex/core/FlashInterlock.hpp"
#include "vertex/core/LineBuffer.hpp"
#include "vertex/core/RamCode.hpp"
#include "vertex/hal/IBlobStore.hpp"
#include "vertex/hal/IBoardReset.hpp"
#include "vertex/hal/IConsole.hpp"
#include "vertex/hal/IDriverBus.hpp"
#include "vertex/hal/IDriverEnable.hpp"
#include "vertex/hal/IEndStops.hpp"
#include "vertex/hal/IFlash.hpp"
#include "vertex/hal/IHeater.hpp"
#include "vertex/hal/IHeaterSensor.hpp"
#include "vertex/hal/ITickSource.hpp"
#include "vertex/hal/IWatchdog.hpp"

namespace vertex::platform
{

class StepOutput;

// What a failed assertion stops besides the drivers. The root calls it once, before anything
// moves; the handler is reached from anywhere, so this is one of the globals (conventions §5).
void setAssertTargets(core::EstopLatch& latch, StepOutput& steps);

// Blocks the calling task for one tick of the scheduler, 1 ms, so that the idle task of its core,
// which the watchdog also watches, gets to run.
void sleepOneTick();

// The calling task, the state task, above every other of its core, so that the network does not
// delay it (ADR 0021). Tasks that take the priority of their creator are started before.
void raiseStateTask();

// Drives DRIVER_ENABLE to its disabled level, with no object and no flash: the e-stop and a
// failed assertion use it. The pin has to be an output already (DriverEnable::init).
// ISR-SAFE
VERTEX_RAM_CODE void disableDriversNow();

// Drives the gate of the bed heater low, with no object and no flash, and reads what it was last
// told. The pin has to be an output already (BedGate::init).
// ISR-SAFE
VERTEX_RAM_CODE void bedHeaterOffNow();
// ISR-SAFE
VERTEX_RAM_CODE bool bedHeaterOnNow();

// The e-stop of a context that cannot wait for the state task, with nothing but registers: the
// drivers and the bed off, the latch tripped with `reason` and the step output aborted (#26). Needs
// setAssertTargets first.
// ISR-SAFE
VERTEX_RAM_CODE void cutOutputsNow(core::EstopReason reason);

// The gate of the MOSFET of the bed, high is on (hardware §1.1).
class BedGate final : public hal::IHeater
{
  public:
    // Makes the pin an output, low. First thing at boot, with the drivers.
    [[nodiscard]] core::Status init();
    void set(bool on) override;
    // ISR-SAFE
    VERTEX_RAM_CODE void off() override;
    bool on() const override { return bedHeaterOnNow(); }
};

// The thermistor of the bed on ADC1 (hardware §1.1). The count is proportional to the voltage at
// the pin, 0 to 4095 for 0 to 3.3 V: the raw scale of the chip is not linear and ends under it.
class BedSensor final : public hal::IHeaterSensor
{
  public:
    [[nodiscard]] core::Status init();
    [[nodiscard]] core::Status read(uint16_t& count) override;

  private:
    adc_oneshot_unit_handle_t unit_ = nullptr;
    adc_cali_handle_t calibration_ = nullptr;
};

// X_MIN, Y_MIN and Z_MIN with the internal pull-up, so an open or unwired input reads as pressed
// (hardware §1.2). The rising edge of the armed one aborts the step output from its interrupt.
// TODO(#159): bounce and line noise are not measured.
class EndStops final : public hal::IEndStops
{
  public:
    // Called once, from the state task, whose core takes the interrupt.
    [[nodiscard]] core::Status init(StepOutput& steps);
    bool available() const override { return true; }
    bool pressed(uint8_t axis) const override;
    void arm(uint8_t axis) override;
    void disarm() override;
    bool fired() const override { return fired_.load(std::memory_order_acquire); }

  private:
    // ISR-SAFE
    VERTEX_RAM_CODE static void onEdge(void* context);

    StepOutput* steps_ = nullptr;
    std::atomic<uint32_t> armed_mask_{0}; // the input of the armed switch in GPIO_IN, 0 for none
    std::atomic<bool> fired_{false};
};

class DriverEnable final : public hal::IDriverEnable
{
  public:
    // Makes the pin an output at the disabled level. First thing at boot: the line floats until
    // then (hardware §1.2).
    [[nodiscard]] core::Status init();
    void enable() override;
    // ISR-SAFE
    VERTEX_RAM_CODE void disable() override;
    bool enabled() const override { return enabled_.load(std::memory_order_relaxed); }

  private:
    std::atomic<bool> enabled_{false};
};

// The one UART line of the three drivers: TX reaches it through 1 kOhm and RX sits on it, so
// every byte sent comes back (hardware §1.2).
class DriverBus final : public hal::IDriverBus
{
  public:
    [[nodiscard]] core::Status init();
    [[nodiscard]] core::Status transfer(const uint8_t* request, size_t request_length,
                                        uint8_t* reply, size_t reply_length) override;
};

class TickSource final : public hal::ITickSource
{
  public:
    [[nodiscard]] core::Status init();
    core::Tick now() const override;
    // The low 32 bits of now(), for an interrupt that runs with the cache off: not through the
    // table of the interface, which is in flash.
    // ISR-SAFE
    VERTEX_RAM_CODE uint32_t isrTick() const;

  private:
    gptimer_handle_t timer_ = nullptr;
};

// The USB Serial/JTAG port (hardware §1.1), shared with the log output of ESP-IDF.
class Console final : public hal::IConsole
{
  public:
    [[nodiscard]] core::Status init();
    [[nodiscard]] bool readLine(char* out, size_t capacity) override;
    void writeLine(const char* text) override;

  private:
    core::LineBuffer<128> line_;
};

// The task watchdog, on the task that calls start() and on the idle tasks, with a panic.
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

// The two configuration copies, a sector each in the `config` partition (storage §3).
class BlobStore final : public hal::IBlobStore
{
  public:
    [[nodiscard]] core::Status init(const char* label);
    [[nodiscard]] core::Status read(uint8_t copy, uint8_t* out, size_t size) override;

  private:
    const esp_partition_t* partition_ = nullptr;
};

// A data partition for writing, `config` or `mesh`, through storage::FlashGate only (ADR 0014).
class Flash final : public hal::IFlash
{
  public:
    [[nodiscard]] core::Status init(const char* label);
    [[nodiscard]] core::Status erase(uint32_t sector) override;
    [[nodiscard]] core::Status write(uint32_t offset, const uint8_t* data, size_t size) override;

  private:
    const esp_partition_t* partition_ = nullptr;
};

// The wrap of the ESP-IDF write functions (FlashWrap.cpp) takes this lock from the call on; before
// it, writes pass. The writes and erases it lets through, and those it refuses, are counted.
void setFlashInterlock(core::FlashInterlock& lock);
uint32_t flashWritesPassed();
// Time since boot of the last one let through, 0 with none.
uint32_t flashLastWriteMs();
uint32_t flashWritesRefused();

// What the last failed assertion left in RTC memory, which a reset keeps and a power cycle does
// not. No flash write: the board may be moving (rule 2).
struct AssertRecord
{
    uint32_t magic; // ASSERT_MAGIC when the other two fields mean something
    uint32_t id;
    uint32_t line;
};

constexpr uint32_t ASSERT_MAGIC = 0x56545841;

extern AssertRecord assert_record;

} // namespace vertex::platform
