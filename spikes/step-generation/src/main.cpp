// Step-generation spike, experiment 1 (issue #12): bring-up of LCD_CAM i80 + GDMA as a step
// generator. Throwaway. Nothing here is production code and nothing is inherited from the
// previous codebase except the question; every number below is printed, not assumed.
//
// Three questions, answered by this one run:
//   A. Which step-clock rates are reachable, and is the rate the register values claim the
//      rate the stream ran at?                                        (rate sweep)
//   B. Is a 2 us STEP pulse reproduced at each rate, with the right count?  (same sweep)
//   C. What do the STEP and DIR pins do when the stream ends, and when it starves?
//                                                                      (idle cases)
//
// No motors, no heaters. DRIVER_ENABLE (GPIO 8) is driven high, so the drivers stay disabled
// even if one is connected. Pins come from docs/architecture/hardware.md section 1.1.

#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include <driver/gpio.h>
#include <driver/pulse_cnt.h>
#include <esp_heap_caps.h>
#include <esp_private/gdma.h>
#include <esp_private/periph_ctrl.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <hal/dma_types.h>
#include <hal/gpio_ll.h>
#include <hal/lcd_ll.h>
#include <hal/lcd_periph.h>
#include <soc/lcd_cam_struct.h>

namespace
{

// ---- Pins (hardware.md 1.1) and lane assignment -------------------------------------------

constexpr int AXES = 3;
constexpr gpio_num_t STEP_PINS[AXES] = {GPIO_NUM_15, GPIO_NUM_6, GPIO_NUM_4};  // X, Y, Z
constexpr gpio_num_t DIR_PINS[AXES] = {GPIO_NUM_16, GPIO_NUM_7, GPIO_NUM_5};   // X, Y, Z
constexpr gpio_num_t DRIVER_ENABLE = GPIO_NUM_8;  // active low
constexpr gpio_num_t MARKER = GPIO_NUM_2;         // free pin, analyser channel for case ids

// Bus lanes 0..2 are STEP X/Y/Z and 3..5 are DIR X/Y/Z. Lanes 6 and 7 are not routed.
constexpr uint8_t STEP_MASK = 0x07U;
constexpr uint8_t DIR_X = 1U << 3U;
constexpr uint8_t DIR_Z = 1U << 5U;
constexpr uint8_t SWEEP_DIR = DIR_X | DIR_Z;  // X and Z high, Y low: three distinct levels

// ---- Stream geometry ----------------------------------------------------------------------

constexpr std::size_t BUFFER_BYTES = 4092;  // a GDMA descriptor holds at most 4095
constexpr std::size_t SWEEP_BUFFERS = 8;
constexpr std::size_t SWEEP_BYTES = SWEEP_BUFFERS * BUFFER_BYTES;
constexpr std::size_t DESCRIPTORS = SWEEP_BUFFERS + 1;  // one spare, owned by the CPU, to stall on

constexpr uint32_t LCD_SOURCE_HZ = 160000000;
constexpr uint32_t DIV_NUM_MAX = 256;
constexpr uint32_t PRESCALE_MAX = 64;

constexpr uint32_t PULSE_NS = 2000;  // firmware standard, issue #12
// Pulse period per axis in us: distinct so the three traces are told apart on the analyser.
constexpr uint32_t PERIOD_US[AXES] = {100, 200, 400};

constexpr uint32_t RATES_HZ[] = {10000000, 5000000, 4000000, 2500000, 2000000, 1000000, 500000};

dma_descriptor_t* g_desc = nullptr;
uint8_t* g_buf[DESCRIPTORS] = {};
gdma_channel_handle_t g_dma = nullptr;
SemaphoreHandle_t g_done = nullptr;
pcnt_unit_handle_t g_pcnt[AXES] = {};

volatile int64_t g_eof_us = 0;
volatile uint32_t g_eof_count = 0;
volatile uint32_t g_err_count = 0;

bool onEof(gdma_channel_handle_t, gdma_event_data_t*, void*)
{
    g_eof_us = esp_timer_get_time();
    g_eof_count = g_eof_count + 1U;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(g_done, &woken);
    return woken == pdTRUE;
}

bool onDescrErr(gdma_channel_handle_t, gdma_event_data_t*, void*)
{
    g_err_count = g_err_count + 1U;
    return false;
}

// ---- Peripheral setup ---------------------------------------------------------------------

/// PCLK = 160 MHz / div_num / prescale. Smallest div_num that divides both exactly.
bool findDividers(uint32_t wanted_hz, uint32_t& div_num, uint32_t& prescale)
{
    for (uint32_t d = 2; d <= DIV_NUM_MAX; ++d) {
        if (LCD_SOURCE_HZ % d != 0) {
            continue;
        }
        const uint32_t lcd_clk = LCD_SOURCE_HZ / d;
        if (lcd_clk % wanted_hz != 0) {
            continue;
        }
        const uint32_t p = lcd_clk / wanted_hz;
        if (p >= 1 && p <= PRESCALE_MAX) {
            div_num = d;
            prescale = p;
            return true;
        }
    }
    return false;
}

void routeOutput(gpio_num_t pin, int signal)
{
    gpio_config_t cfg{};
    cfg.pin_bit_mask = 1ULL << static_cast<uint32_t>(pin);
    cfg.mode = GPIO_MODE_INPUT_OUTPUT;  // readable, so the firmware can report the pad level
    gpio_config(&cfg);
    esp_rom_gpio_connect_out_signal(pin, static_cast<uint32_t>(signal), false, false);
}

void configureLcd(uint32_t div_num, uint32_t prescale, bool always_out)
{
    lcd_ll_enable_clock(&LCD_CAM, true);
    lcd_ll_select_clk_src(&LCD_CAM, LCD_CLK_SRC_PLL160M);
    lcd_ll_set_group_clock_coeff(&LCD_CAM, static_cast<int>(div_num), 0, 0);
    lcd_ll_set_pixel_clock_prescale(&LCD_CAM, prescale);
    lcd_ll_set_clock_idle_level(&LCD_CAM, true);
    lcd_ll_set_pixel_clock_edge(&LCD_CAM, false);
    lcd_ll_enable_rgb_mode(&LCD_CAM, false);
    lcd_ll_set_data_wire_width(&LCD_CAM, 8);
    lcd_ll_set_dma_read_stride(&LCD_CAM, 8);
    lcd_ll_enable_output_always_on(&LCD_CAM, always_out);
    lcd_ll_set_phase_cycles(&LCD_CAM, 0, 0, 1);
    lcd_ll_enable_auto_next_frame(&LCD_CAM, false);
    lcd_ll_fifo_reset(&LCD_CAM);
    lcd_ll_reset(&LCD_CAM);
}

void setupPcnt()
{
    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_config_t unit_cfg{};
        unit_cfg.low_limit = -1;
        unit_cfg.high_limit = 32767;
        ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &g_pcnt[a]));
        pcnt_chan_config_t chan_cfg{};
        chan_cfg.edge_gpio_num = STEP_PINS[a];
        chan_cfg.level_gpio_num = -1;
        pcnt_channel_handle_t chan = nullptr;
        ESP_ERROR_CHECK(pcnt_new_channel(g_pcnt[a], &chan_cfg, &chan));
        ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_HOLD));
        ESP_ERROR_CHECK(pcnt_unit_enable(g_pcnt[a]));
        ESP_ERROR_CHECK(pcnt_unit_clear_count(g_pcnt[a]));
        ESP_ERROR_CHECK(pcnt_unit_start(g_pcnt[a]));
    }
}

void setupDma()
{
    g_done = xSemaphoreCreateBinary();
    g_desc = static_cast<dma_descriptor_t*>(
        heap_caps_calloc(DESCRIPTORS, sizeof(dma_descriptor_t), MALLOC_CAP_DMA));
    for (std::size_t i = 0; i < DESCRIPTORS; ++i) {
        g_buf[i] = static_cast<uint8_t*>(heap_caps_calloc(BUFFER_BYTES, 1, MALLOC_CAP_DMA));
    }
    assert(g_desc != nullptr);

    PERIPH_RCC_ACQUIRE_ATOMIC(PERIPH_LCD_CAM_MODULE, ref_count)
    {
        if (ref_count == 0) {
            lcd_ll_enable_bus_clock(0, true);
            lcd_ll_reset_register(0);
        }
    }

    gdma_channel_alloc_config_t alloc{};
    ESP_ERROR_CHECK(gdma_new_ahb_channel(&alloc, &g_dma, nullptr));
    ESP_ERROR_CHECK(gdma_connect(g_dma, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_LCD, 0)));
    gdma_strategy_config_t strategy{};
    strategy.owner_check = true;
    strategy.auto_update_desc = true;
    ESP_ERROR_CHECK(gdma_apply_strategy(g_dma, &strategy));
    gdma_tx_event_callbacks_t callbacks{};
    callbacks.on_trans_eof = onEof;
    callbacks.on_descr_err = onDescrErr;
    ESP_ERROR_CHECK(gdma_register_tx_event_callbacks(g_dma, &callbacks, nullptr));
}

void setupPins()
{
    // Disabled drivers first, whatever happens next.
    gpio_config_t cfg{};
    cfg.pin_bit_mask = (1ULL << static_cast<uint32_t>(DRIVER_ENABLE)) |
                       (1ULL << static_cast<uint32_t>(MARKER));
    cfg.mode = GPIO_MODE_OUTPUT;
    gpio_config(&cfg);
    gpio_set_level(DRIVER_ENABLE, 1);
    gpio_set_level(MARKER, 0);

    const soc_lcd_i80_signal_desc_t& sig = soc_lcd_i80_signals[0];
    for (int a = 0; a < AXES; ++a) {
        routeOutput(STEP_PINS[a], sig.data_sigs[a]);
        routeOutput(DIR_PINS[a], sig.data_sigs[AXES + a]);
    }
}

// ---- Stream building and running ----------------------------------------------------------

/// Chains `buffers` descriptors owned by the DMA. With `stall`, the next descriptor is left
/// owned by the CPU, so the engine has nothing to read after the last real one.
void linkChain(std::size_t buffers, bool stall)
{
    for (std::size_t i = 0; i < buffers; ++i) {
        g_desc[i].dw0.size = BUFFER_BYTES;
        g_desc[i].dw0.length = BUFFER_BYTES;
        g_desc[i].dw0.suc_eof = (!stall && i == buffers - 1) ? 1 : 0;
        g_desc[i].dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        g_desc[i].buffer = g_buf[i];
        g_desc[i].next = (i + 1 < buffers || stall) ? &g_desc[i + 1] : nullptr;
    }
    if (stall) {
        g_desc[buffers].dw0.size = BUFFER_BYTES;
        g_desc[buffers].dw0.length = BUFFER_BYTES;
        g_desc[buffers].dw0.suc_eof = 1;
        g_desc[buffers].dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_CPU;
        g_desc[buffers].buffer = g_buf[buffers];
        g_desc[buffers].next = nullptr;
    }
}

void startStream()
{
    xSemaphoreTake(g_done, 0);
    g_eof_count = 0;
    g_err_count = 0;
    ESP_ERROR_CHECK(gdma_reset(g_dma));
    ESP_ERROR_CHECK(gdma_start(g_dma, reinterpret_cast<intptr_t>(&g_desc[0])));
    lcd_ll_start(&LCD_CAM);
}

void stopStream()
{
    lcd_ll_stop(&LCD_CAM);
    gdma_stop(g_dma);
}

// ---- Rate sweep ---------------------------------------------------------------------------

struct SweepPlan
{
    uint32_t pulse_ticks;
    uint32_t period_ticks[AXES];
    uint32_t expected[AXES];
};

/// One pulse per axis period, pulse_ticks wide, starting a quarter period in. A pulse that
/// would not fit before the last tick is not emitted, and the last tick is always idle.
bool buildSweep(uint32_t rate_hz, SweepPlan& plan)
{
    plan.pulse_ticks =
        static_cast<uint32_t>((static_cast<uint64_t>(PULSE_NS) * rate_hz + 500000000ULL) /
                              1000000000ULL);
    if (plan.pulse_ticks == 0) {
        plan.pulse_ticks = 1;
    }
    for (int a = 0; a < AXES; ++a) {
        const uint64_t ticks = static_cast<uint64_t>(PERIOD_US[a]) * rate_hz;
        if (ticks % 1000000ULL != 0) {
            return false;  // period not a whole number of ticks at this rate
        }
        plan.period_ticks[a] = static_cast<uint32_t>(ticks / 1000000ULL);
    }

    for (std::size_t b = 0; b < SWEEP_BUFFERS; ++b) {
        std::memset(g_buf[b], SWEEP_DIR, BUFFER_BYTES);
    }
    for (int a = 0; a < AXES; ++a) {
        plan.expected[a] = 0;
        const uint32_t period = plan.period_ticks[a];
        for (uint32_t start = period / 4; start + plan.pulse_ticks < SWEEP_BYTES;
             start += period) {
            for (uint32_t t = start; t < start + plan.pulse_ticks; ++t) {
                g_buf[t / BUFFER_BYTES][t % BUFFER_BYTES] |= static_cast<uint8_t>(1U << a);
            }
            ++plan.expected[a];
        }
    }
    return true;
}

void sweepOne(uint32_t rate_hz)
{
    uint32_t div_num = 0;
    uint32_t prescale = 0;
    if (!findDividers(rate_hz, div_num, prescale)) {
        std::printf("%9" PRIu32 " Hz  UNREACHABLE (no exact div_num/prescale pair)\n", rate_hz);
        return;
    }
    SweepPlan plan{};
    if (!buildSweep(rate_hz, plan)) {
        std::printf("%9" PRIu32 " Hz  SKIPPED (an axis period is not a whole number of ticks)\n",
                    rate_hz);
        return;
    }

    configureLcd(div_num, prescale, true);
    linkChain(SWEEP_BUFFERS, false);
    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_clear_count(g_pcnt[a]);
    }

    // Analyser alignment: marker high for the whole stream.
    gpio_set_level(MARKER, 1);
    gdma_reset(g_dma);
    xSemaphoreTake(g_done, 0);
    g_eof_count = 0;
    g_err_count = 0;
    ESP_ERROR_CHECK(gdma_start(g_dma, reinterpret_cast<intptr_t>(&g_desc[0])));
    const int64_t t0 = esp_timer_get_time();
    lcd_ll_start(&LCD_CAM);
    const uint32_t expected_ms =
        static_cast<uint32_t>(static_cast<uint64_t>(SWEEP_BYTES) * 1000ULL / rate_hz);
    const bool done = xSemaphoreTake(g_done, pdMS_TO_TICKS(expected_ms + 1000)) == pdTRUE;
    const int64_t t1 = g_eof_us;
    // EOF fires when the DMA has read the last descriptor, about 170 ticks before the LCD has
    // clocked the last byte out (experiment 1, first run: stopping at EOF lost the tail). The
    // tick is 10 ms, so this rounds up to one tick.
    vTaskDelay(pdMS_TO_TICKS(20));
    stopStream();
    gpio_set_level(MARKER, 0);

    int counts[AXES] = {};
    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_get_count(g_pcnt[a], &counts[a]);
    }

    std::printf("%9" PRIu32 " Hz  div_num=%3" PRIu32 " prescale=%2" PRIu32 "  ", rate_hz, div_num,
                prescale);
    if (!done) {
        std::printf("DID NOT COMPLETE (descriptor errors %" PRIu32 ")\n", g_err_count);
        return;
    }
    const double elapsed_us = static_cast<double>(t1 - t0);
    const double measured_hz = static_cast<double>(SWEEP_BYTES) * 1.0e6 / elapsed_us;
    std::printf("measured %10.1f Hz (%+.2f%%)  %.0f us for %u ticks\n", measured_hz,
                (measured_hz - static_cast<double>(rate_hz)) * 100.0 / static_cast<double>(rate_hz),
                elapsed_us, static_cast<unsigned>(SWEEP_BYTES));
    std::printf("             tick %.1f ns, pulse %u ticks = %.1f ns (target %u ns)\n",
                1.0e9 / static_cast<double>(rate_hz), static_cast<unsigned>(plan.pulse_ticks),
                static_cast<double>(plan.pulse_ticks) * 1.0e9 / static_cast<double>(rate_hz),
                static_cast<unsigned>(PULSE_NS));
    const char* axis_name = "XYZ";
    for (int a = 0; a < AXES; ++a) {
        std::printf("             %c: expected %3" PRIu32 " pulses, PCNT %3d  %s\n", axis_name[a],
                    plan.expected[a], counts[a],
                    (static_cast<uint32_t>(counts[a]) == plan.expected[a]) ? "ok" : "MISMATCH");
    }
    std::fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(300));
}

// ---- Idle-level cases ---------------------------------------------------------------------

const char* levels(char (&out)[12])
{
    // STEP X Y Z | DIR X Y Z, as read back from the pads.
    int n = 0;
    for (int a = 0; a < AXES; ++a) {
        out[n++] = gpio_get_level(STEP_PINS[a]) ? '1' : '0';
    }
    out[n++] = '|';
    for (int a = 0; a < AXES; ++a) {
        out[n++] = gpio_get_level(DIR_PINS[a]) ? '1' : '0';
    }
    out[n] = '\0';
    return out;
}

void markerPulses(int count)
{
    for (int i = 0; i < count; ++i) {
        gpio_set_level(MARKER, 1);
        esp_rom_delay_us(20);
        gpio_set_level(MARKER, 0);
        esp_rom_delay_us(20);
    }
}

/// One idle case at 1 MHz. The first buffer is quiet (DIR pattern only) except for one
/// 2 us pulse on X so the capture shows the stream ran. The last byte carries `last_step`.
void idleCase(int id, bool stall, bool last_high, bool always_out)
{
    uint32_t div_num = 0;
    uint32_t prescale = 0;
    findDividers(1000000, div_num, prescale);
    configureLcd(div_num, prescale, always_out);

    std::memset(g_buf[0], SWEEP_DIR, BUFFER_BYTES);
    g_buf[0][1000] |= 0x01U;
    g_buf[0][1001] |= 0x01U;
    if (last_high) {
        g_buf[0][BUFFER_BYTES - 1] |= STEP_MASK;
    }
    linkChain(1, stall);

    std::printf("case %d: stream %s, last byte STEP %s, always_out %s\n", id,
                stall ? "starves (next descriptor owned by CPU)" : "ends (EOF)",
                last_high ? "HIGH" : "low", always_out ? "on" : "off");

    markerPulses(id);
    startStream();
    vTaskDelay(pdMS_TO_TICKS(20));  // the 4 ms stream is long over
    char a[12];
    std::printf("  +20 ms   STEP|DIR %s  eof=%" PRIu32 " descr_err=%" PRIu32 "\n", levels(a),
                g_eof_count, g_err_count);
    vTaskDelay(pdMS_TO_TICKS(300));
    std::printf("  +320 ms  STEP|DIR %s\n", levels(a));
    stopStream();
    esp_rom_delay_us(100);
    std::printf("  stopped  STEP|DIR %s\n", levels(a));
    vTaskDelay(pdMS_TO_TICKS(300));
    std::printf("  +620 ms  STEP|DIR %s\n", levels(a));
    std::fflush(stdout);
}

void experimentTask(void*)
{
    setupPins();
    setupPcnt();
    setupDma();

    std::printf("\n=== step-generation experiment 1: LCD_CAM i80 bring-up ===\n");
    std::printf("DRIVER_ENABLE (GPIO 8) held high: drivers disabled. No motors.\n");
    std::printf("analyser: STEP X/Y/Z = GPIO 15/6/4, DIR X/Y/Z = 16/7/5, ENABLE = 8, marker = 2\n");
    std::printf("capture starts in 10 s; the marker is high for each rate and pulses N times\n");
    std::printf("at the start of idle case N.\n");
    std::fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(10000));

    std::printf("\n-- rate sweep: %u ticks per rate, pulse target %u ns --\n",
                static_cast<unsigned>(SWEEP_BYTES), static_cast<unsigned>(PULSE_NS));
    for (const uint32_t rate : RATES_HZ) {
        sweepOne(rate);
    }

    std::printf("\n-- idle cases at 1 MHz --\n");
    int id = 1;
    for (const bool stall : {false, true}) {
        for (const bool last_high : {false, true}) {
            for (const bool always_out : {true, false}) {
                idleCase(id++, stall, last_high, always_out);
            }
        }
    }

    std::printf("\n=== experiment 1 complete; reset the board to run again ===\n");
    std::fflush(stdout);
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        std::printf("[idle]\n");
        std::fflush(stdout);
    }
}

}  // namespace

extern "C" void app_main()
{
    xTaskCreatePinnedToCore(experimentTask, "exp1", 8192, nullptr, 5, nullptr, 1);
}
