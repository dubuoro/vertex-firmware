#include "StepOutput.hpp"

#include "esp_cpu.h"
#include "esp_private/periph_ctrl.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_sig_map.h"
// IDF's LCD_CAM register functions trip the conversion warnings; off for these includes only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include "hal/lcd_ll.h"
#include "hal/lcd_periph.h"

#include "soc/lcd_cam_struct.h"
#pragma GCC diagnostic pop

#include "vertex/core/assertion.hpp"

namespace vertex::platform
{

namespace
{

// STEP and DIR of X, Y, Z (hardware §1.1). STEP is on the data lines 0 to 2 of the LCD_CAM and DIR
// on 3 to 5, the lanes of motion::stepLane and motion::dirLane.
constexpr gpio_num_t STEP_X = GPIO_NUM_15;
constexpr gpio_num_t STEP_Y = GPIO_NUM_6;
constexpr gpio_num_t STEP_Z = GPIO_NUM_4;
constexpr gpio_num_t DIR_X = GPIO_NUM_16;
constexpr gpio_num_t DIR_Y = GPIO_NUM_7;
constexpr gpio_num_t DIR_Z = GPIO_NUM_5;
constexpr uint32_t STEP_MASK = (1U << STEP_X) | (1U << STEP_Y) | (1U << STEP_Z);
static_assert(STEP_X < 32 && STEP_Y < 32 && STEP_Z < 32, "the first of the two output registers");
constexpr int AXES = 3;

// 160 MHz / 2 / 40 = the 2 MHz step clock (ADR 0002).
constexpr uint32_t CLOCK_DIVIDER = 2;
constexpr uint32_t CLOCK_PRESCALE = 40;
static_assert(160000000 / CLOCK_DIVIDER / CLOCK_PRESCALE == 2000000, "one byte per tick");

static_assert(hal::STEP_BUFFER_BYTES <= 4095, "one descriptor holds a buffer");

constexpr uint32_t SETUP_STACK = 4096;
constexpr BaseType_t PRINT_PATH_CORE = 1; // resources §1

// The STEP pads taken from the LCD_CAM and driven low by the GPIO output register. Written out for
// each pin: a table of pins would sit in flash (phase 0 report, #61).
__attribute__((always_inline)) inline void forceStepsLow()
{
    REG_WRITE(GPIO_OUT_W1TC_REG, STEP_MASK);
    esp_rom_gpio_connect_out_signal(STEP_X, SIG_GPIO_OUT_IDX, false, false);
    esp_rom_gpio_connect_out_signal(STEP_Y, SIG_GPIO_OUT_IDX, false, false);
    esp_rom_gpio_connect_out_signal(STEP_Z, SIG_GPIO_OUT_IDX, false, false);
}

// A clean transmitter: no byte of the last stream survives the resets.
void configureLcd()
{
    lcd_ll_enable_clock(&LCD_CAM, true);
    lcd_ll_select_clk_src(&LCD_CAM, LCD_CLK_SRC_PLL160M);
    lcd_ll_set_group_clock_coeff(&LCD_CAM, CLOCK_DIVIDER, 0, 0);
    lcd_ll_set_pixel_clock_prescale(&LCD_CAM, CLOCK_PRESCALE);
    lcd_ll_set_clock_idle_level(&LCD_CAM, true);
    lcd_ll_set_pixel_clock_edge(&LCD_CAM, false);
    lcd_ll_enable_rgb_mode(&LCD_CAM, false);
    lcd_ll_set_data_wire_width(&LCD_CAM, 8);
    lcd_ll_set_dma_read_stride(&LCD_CAM, 8);
    lcd_ll_enable_output_always_on(&LCD_CAM, true);
    lcd_ll_set_phase_cycles(&LCD_CAM, 0, 0, 1);
    lcd_ll_enable_auto_next_frame(&LCD_CAM, false);
    lcd_ll_fifo_reset(&LCD_CAM);
    lcd_ll_reset(&LCD_CAM);
}

void connectToLcd(gpio_num_t pin, int lane)
{
    esp_rom_gpio_connect_out_signal(
        pin, static_cast<uint32_t>(soc_lcd_i80_signals[0].data_sigs[lane]), false, false);
}

} // namespace

core::Status StepOutput::init()
{
    struct Job
    {
        StepOutput* output;
        TaskHandle_t caller;
        core::Status result;
    };
    Job job{this, xTaskGetCurrentTaskHandle(), core::Status::IoError};
    const auto run = [](void* context) {
        Job& j = *static_cast<Job*>(context);
        j.result = j.output->setUp();
        xTaskNotifyGive(j.caller);
        vTaskDelete(nullptr);
    };
    if (xTaskCreatePinnedToCore(run, "step_setup", SETUP_STACK, &job, uxTaskPriorityGet(nullptr),
                                nullptr, PRINT_PATH_CORE) != pdPASS) {
        return core::Status::IoError;
    }
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    return job.result;
}

core::Status StepOutput::setUp()
{
    PERIPH_RCC_ACQUIRE_ATOMIC(PERIPH_LCD_CAM_MODULE, ref_count)
    {
        if (ref_count == 0) {
            lcd_ll_enable_bus_clock(0, true);
            lcd_ll_reset_register(0);
        }
    }
    configureLcd();

    // STEP low from the GPIO register until the first stream; DIR follows the LCD_CAM.
    gpio_config_t pins{};
    pins.pin_bit_mask = STEP_MASK | (1ULL << DIR_X) | (1ULL << DIR_Y) | (1ULL << DIR_Z);
    pins.mode = GPIO_MODE_OUTPUT;
    REG_WRITE(GPIO_OUT_W1TC_REG, STEP_MASK);
    if (gpio_config(&pins) != ESP_OK) {
        return core::Status::IoError;
    }
#ifdef VERTEX_BENCH
    // After gpio_config, which would turn the input of the pads off again.
    if (setUpPinCounters() != core::Status::Ok) {
        return core::Status::IoError;
    }
#endif
    forceStepsLow();
    connectToLcd(DIR_X, AXES + 0);
    connectToLcd(DIR_Y, AXES + 1);
    connectToLcd(DIR_Z, AXES + 2);

    gdma_channel_alloc_config_t channel{};
    // The fill goes on while the cache is off (phase 0 report, experiment 3).
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion" // IDF declares the flag as a signed 1-bit field
    channel.flags.isr_cache_safe = 1;
#pragma GCC diagnostic pop
    gdma_channel_handle_t dma = nullptr;
    if (gdma_new_ahb_channel(&channel, &dma, nullptr) != ESP_OK) {
        return core::Status::IoError;
    }
    gdma_strategy_config_t strategy{};
    strategy.owner_check = true; // a buffer not refilled stops the stream instead of replaying
    strategy.auto_update_desc = true;
    gdma_tx_event_callbacks_t callbacks{};
    callbacks.on_trans_eof = onBufferSent;
    callbacks.on_descr_err = onRingDry;
    if (gdma_connect(dma, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_LCD, 0)) != ESP_OK ||
        gdma_apply_strategy(dma, &strategy) != ESP_OK ||
        gdma_register_tx_event_callbacks(dma, &callbacks, this) != ESP_OK) {
        return core::Status::IoError;
    }
    dma_ = dma;
    return core::Status::Ok;
}

core::Status StepOutput::start(hal::StepFiller filler)
{
    if (dma_ == nullptr) {
        return core::Status::IoError;
    }
    // Read first: an abort from here on cancels this start.
    const uint32_t aborts = aborts_.load(std::memory_order_acquire);
    if (running_.load(std::memory_order_acquire)) {
        return core::Status::Rejected;
    }
    // A fill of a stream aborted from an interrupt may still run on the other core. Sequentially
    // consistent, as the stores of refill() and abort(): each side writes its flag and then reads
    // the other's.
    while (filling_.load(std::memory_order_seq_cst)) {
    }
    configureLcd();
    if (gdma_reset(dma_) != ESP_OK) {
        return core::Status::IoError;
    }
    filler_ = filler;
    next_ = 0;
    for (size_t i = 0; i < hal::STEP_BUFFER_COUNT; ++i) {
        filler.fn(filler.context, ring_[i]);
        dma_descriptor_t& d = descriptors_[i];
        d.dw0.size = hal::STEP_BUFFER_BYTES;
        d.dw0.length = hal::STEP_BUFFER_BYTES;
        d.dw0.suc_eof = 1;
        d.dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        d.buffer = ring_[i];
        d.next = &descriptors_[(i + 1) % hal::STEP_BUFFER_COUNT];
    }
    __sync_synchronize();
    if (gdma_start(dma_, reinterpret_cast<intptr_t>(&descriptors_[0])) != ESP_OK) {
        return core::Status::IoError;
    }
    esp_rom_delay_us(1); // the first bytes reach the FIFO of the LCD_CAM
    portENTER_CRITICAL(&lock_);
    const bool cancelled = aborts_.load(std::memory_order_relaxed) != aborts; // under the lock
    if (cancelled) {
        (void)gdma_stop(dma_);
    } else {
        connectToLcd(STEP_X, 0);
        connectToLcd(STEP_Y, 1);
        connectToLcd(STEP_Z, 2);
        running_.store(true, std::memory_order_seq_cst);
        if (clock_ != nullptr) {
            start_tick_ = clock_->now(); // the first byte leaves with the next line
        }
        lcd_ll_start(&LCD_CAM);
    }
    portEXIT_CRITICAL(&lock_);
    return cancelled ? core::Status::Rejected : core::Status::Ok;
}

// The order of the spike that quiets STEP first: the pads, the transmitter, the DMA. The last
// pulse may be cut short (#54).
void StepOutput::abort()
{
    portENTER_CRITICAL_SAFE(&lock_);
    // Written under the lock alone.
    aborts_.store(aborts_.load(std::memory_order_relaxed) + 1U, std::memory_order_release);
    running_.store(false, std::memory_order_seq_cst);
    if (dma_ != nullptr) {
        forceStepsLow();
        lcd_ll_stop(&LCD_CAM);
        (void)gdma_stop(dma_);
    }
    portEXIT_CRITICAL_SAFE(&lock_);
    // A task may plan the next move as soon as this returns, so no fill is left running. An
    // interrupt does not wait: it may be above the fill on its own core.
    if (!xPortInIsrContext()) {
        while (filling_.load(std::memory_order_seq_cst)) {
        }
    }
}

// Fills every buffer the DMA has handed back, in order.
void StepOutput::refill()
{
    filling_.store(true, std::memory_order_seq_cst);
    while (running_.load(std::memory_order_seq_cst)) {
        const size_t slot = next_ % hal::STEP_BUFFER_COUNT;
        volatile dma_descriptor_t& d = descriptors_[slot];
        if (d.dw0.owner != DMA_DESCRIPTOR_BUFFER_OWNER_CPU) {
            break;
        }
#ifdef VERTEX_BENCH
        const uint32_t begin = esp_cpu_get_cycle_count();
#endif
        filler_.fn(filler_.context, ring_[slot]);
#ifdef VERTEX_BENCH
        const uint32_t took = esp_cpu_get_cycle_count() - begin;
        if (took > longest_cycles_.load(std::memory_order_relaxed)) {
            longest_cycles_.store(took, std::memory_order_relaxed);
        }
        fill_cycles_.store(fill_cycles_.load(std::memory_order_relaxed) + took,
                           std::memory_order_relaxed);
#endif
        __sync_synchronize(); // the bytes before the DMA owns them again
        d.dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        ++next_;
    }
    filling_.store(false, std::memory_order_seq_cst);
}

#ifdef VERTEX_BENCH
core::Status StepOutput::setUpPinCounters()
{
    constexpr int pins[AXES] = {STEP_X, STEP_Y, STEP_Z};
    constexpr int dirs[AXES] = {DIR_X, DIR_Y, DIR_Z};
    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_config_t unit{};
        unit.low_limit = -32767;
        unit.high_limit = 32767;
        // A 16-bit counter: the driver adds it up in the interrupt of the two watch points.
#    pragma GCC diagnostic push
#    pragma GCC diagnostic ignored "-Wconversion" // IDF declares the flag as a 1-bit field
        unit.flags.accum_count = 1;
#    pragma GCC diagnostic pop
        pcnt_chan_config_t input{};
        input.edge_gpio_num = pins[a];
        input.level_gpio_num = dirs[a];
        pcnt_channel_handle_t channel = nullptr;
        if (pcnt_new_unit(&unit, &pcnt_[a]) != ESP_OK ||
            pcnt_new_channel(pcnt_[a], &input, &channel) != ESP_OK ||
            pcnt_channel_set_edge_action(channel, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                         PCNT_CHANNEL_EDGE_ACTION_HOLD) != ESP_OK ||
            pcnt_channel_set_level_action(channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                          PCNT_CHANNEL_LEVEL_ACTION_INVERSE) != ESP_OK ||
            pcnt_unit_add_watch_point(pcnt_[a], unit.high_limit) != ESP_OK ||
            pcnt_unit_add_watch_point(pcnt_[a], unit.low_limit) != ESP_OK ||
            pcnt_unit_enable(pcnt_[a]) != ESP_OK || pcnt_unit_clear_count(pcnt_[a]) != ESP_OK ||
            pcnt_unit_start(pcnt_[a]) != ESP_OK) {
            return core::Status::IoError;
        }
    }
    return core::Status::Ok;
}

void StepOutput::takePinSteps(int32_t (&out)[3])
{
    for (int a = 0; a < AXES; ++a) {
        int count = 0;
        (void)pcnt_unit_get_count(pcnt_[a], &count); // fails only for a null unit
        const uint32_t total = static_cast<uint32_t>(count);
        out[a] = static_cast<int32_t>(total - pin_steps_taken_[a]);
        pin_steps_taken_[a] = total;
    }
}

StepOutput::FillStats StepOutput::fillStats() const
{
    const uint32_t per_us = esp_rom_get_cpu_ticks_per_us();
    return {fills_.load(std::memory_order_relaxed),
            gap_cycles_.load(std::memory_order_relaxed) / per_us,
            longest_cycles_.load(std::memory_order_relaxed) / per_us,
            fill_cycles_.load(std::memory_order_relaxed) / per_us,
            service_cycles_.load(std::memory_order_relaxed) / per_us,
            longest_pass_cycles_.load(std::memory_order_relaxed) / per_us};
}
#endif

bool StepOutput::onBufferSent(gdma_channel_handle_t, gdma_event_data_t*, void* context)
{
#ifdef VERTEX_BENCH
    StepOutput& output = *static_cast<StepOutput*>(context);
    const uint32_t now = esp_cpu_get_cycle_count();
    const uint32_t gap = now - output.filled_at_;
    output.filled_at_ = now;
    if (gap > output.gap_cycles_.load(std::memory_order_relaxed)) {
        output.gap_cycles_.store(gap, std::memory_order_relaxed);
    }
    output.fills_.store(output.fills_.load(std::memory_order_relaxed) + 1U,
                        std::memory_order_relaxed);
#endif
    static_cast<StepOutput*>(context)->refill();
    return false;
}

// The state task sees an output that stopped during a move and raises the e-stop (state §4).
bool StepOutput::onRingDry(gdma_channel_handle_t, gdma_event_data_t*, void* context)
{
    StepOutput& output = *static_cast<StepOutput*>(context);
    if (output.running_.load(std::memory_order_acquire)) {
        // Written by this interrupt alone.
        output.underruns_.store(output.underruns_.load(std::memory_order_relaxed) + 1U,
                                std::memory_order_relaxed);
        output.abort();
    }
    return false;
}

} // namespace vertex::platform
