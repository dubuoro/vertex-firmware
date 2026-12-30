#pragma once

// The step output of the main board: the LCD_CAM peripheral fed by GDMA from a ring of bytes
// (ADR 0002), as the experiments 3 and 4 of the step spike ran it (#74).
#include <atomic>
#include <cstdint>

// IDF's DMA descriptor trips -Wconversion in its bit fields; off for these includes only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#include "esp_private/gdma.h"
#include "hal/dma_types.h"
#pragma GCC diagnostic pop
#include "freertos/FreeRTOS.h"
#ifdef VERTEX_BENCH
#    include "driver/pulse_cnt.h"
#endif

#include "Platform.hpp"
#include "vertex/core/RamCode.hpp"
#include "vertex/hal/IStepOutput.hpp"

namespace vertex::platform
{

// The ring and its descriptors are members, 65 KB: the object lives in internal RAM, a static one,
// never on a stack or in PSRAM. The fill runs in the interrupt of the DMA on core 1.
class StepOutput final : public hal::IStepOutput
{
  public:
    // Sets the peripheral up from a task on core 1, so that its interrupt is there, and leaves the
    // STEP lines low. Called once, from a task.
    [[nodiscard]] core::Status init();
    [[nodiscard]] core::Status start(hal::StepFiller filler) override;
    core::Tick startTick() const override { return start_tick_; }
    // Before start(): the start of a stream is read from here.
    void setClock(const TickSource& clock) { clock_ = &clock; }
    // abort() and the callbacks inline all they can (flatten): a register function emitted out of
    // line would land in flash.
    // ISR-SAFE
    VERTEX_RAM_CODE __attribute__((flatten)) void abort() override;
    // False once the DMA has handed every buffer back: the ring is dry, and the interrupt that says
    // so may be masked with its core, where the state task does not see it (#90).
    bool running() const override
    {
        if (!running_.load(std::memory_order_acquire)) {
            return false;
        }
        for (const volatile dma_descriptor_t& d : descriptors_) {
            if (d.dw0.owner != DMA_DESCRIPTOR_BUFFER_OWNER_CPU) {
                return true;
            }
        }
        return false;
    }
    // Streams that ran dry and were stopped: steps were lost.
    uint32_t underruns() const { return underruns_.load(std::memory_order_relaxed); }
#ifdef VERTEX_BENCH
    // What the fill interrupt did since resetFillStats() (#38). A flash operation that holds it
    // back stretches the longest gap, which the STEP edges do not show while the ring covers it.
    // Meaningful during a stream only.
    struct FillStats
    {
        uint32_t fills;
        uint32_t gap_us;
        uint32_t longest_us; // the longest fill of a buffer
        uint32_t fill_us;    // of all the fills
        uint32_t service_us; // in the motion task, without the fills that interrupted it
        uint32_t pass_us;    // the longest pass of the motion task, counted the same way
    };
    // shortcut: the sums are in CPU cycles and wrap after 17 s of busy time; reset with `!fill`.
    void resetFillStats()
    {
        fills_.store(0, std::memory_order_relaxed);
        gap_cycles_.store(0, std::memory_order_relaxed);
        longest_cycles_.store(0, std::memory_order_relaxed);
        fill_cycles_.store(0, std::memory_order_relaxed);
        service_cycles_.store(0, std::memory_order_relaxed);
        longest_pass_cycles_.store(0, std::memory_order_relaxed);
    }
    FillStats fillStats() const;
    // The rising edges on the STEP pins of X, Y and Z since the last call, +1 with DIR high and -1
    // with it low (#368, #369). The PCNT reads the pads, so this is what left the chip. The state
    // task's. A unit for each axis leaves no room for a total: the chip has four.
    void takePinSteps(int32_t (&out)[3]);
    uint32_t fillCycles() const { return fill_cycles_.load(std::memory_order_relaxed); }
    // The motion task's alone.
    void countService(uint32_t cycles)
    {
        service_cycles_.fetch_add(cycles);
        if (cycles > longest_pass_cycles_.load(std::memory_order_relaxed)) {
            longest_pass_cycles_.store(cycles, std::memory_order_relaxed);
        }
    }
#endif

  private:
    core::Status setUp();
#ifdef VERTEX_BENCH
    core::Status setUpPinCounters();
#endif
    // ISR-SAFE
    VERTEX_RAM_CODE __attribute__((flatten)) static bool
    onBufferSent(gdma_channel_handle_t channel, gdma_event_data_t* event, void* context);
    // ISR-SAFE
    VERTEX_RAM_CODE __attribute__((flatten)) static bool
    onRingDry(gdma_channel_handle_t channel, gdma_event_data_t* event, void* context);
    // ISR-SAFE
    VERTEX_RAM_CODE void refill();

    alignas(4) uint8_t ring_[hal::STEP_BUFFER_COUNT][hal::STEP_BUFFER_BYTES] = {};
    alignas(4) dma_descriptor_t descriptors_[hal::STEP_BUFFER_COUNT] = {};
    gdma_channel_handle_t dma_ = nullptr;
    const TickSource* clock_ = nullptr;
    core::Tick start_tick_{}; // the state task's
    hal::StepFiller filler_;  // in DRAM: the interrupt reads it
    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    uint32_t next_ = 0; // the buffer to fill next, counted from the start of the stream
    std::atomic<bool> running_{false};
    std::atomic<bool> filling_{false};
    std::atomic<uint32_t> aborts_{0};
    std::atomic<uint32_t> underruns_{0};
#ifdef VERTEX_BENCH
    uint32_t filled_at_ = 0; // cycle count of core 1, the interrupt's alone
    pcnt_unit_handle_t pcnt_[3] = {};
    uint32_t pin_steps_taken_[3] = {};
    std::atomic<uint32_t> fills_{0};
    std::atomic<uint32_t> gap_cycles_{0};
    std::atomic<uint32_t> longest_cycles_{0};
    std::atomic<uint32_t> fill_cycles_{0};
    std::atomic<uint32_t> service_cycles_{0};
    std::atomic<uint32_t> longest_pass_cycles_{0};
#endif
};

} // namespace vertex::platform
