// Step-generation spike, experiment 2 (issue #12): a circular, owner-bit-guarded ring fed
// while the DMA consumes it, and the accuracy of the edges it produces. Throwaway.
//
// Questions:
//   1. Does the hardware clear the owner bit after consuming a descriptor, and does a ring
//      whose descriptors all carry EOF keep running across the wrap?
//   2. Against the commanded step times of a constant-rate and a trapezoid move, at 40,000
//      and 80,000 steps/s on three axes, how far are the edges (analyser, not firmware)?
//   3. How much lookahead does the ring keep and how long does a refill take, with no
//      other load? (The loaded figures are experiment 3.)
//
// The step times are a closed form evaluated in float on a segment-relative time and added to
// an integer tick base, which is the shape the real solver is expected to have. The analyser
// script (tools/analyze_exp2.py) recomputes the ideal times in double from the same
// parameters, so any difference is the quantisation to ticks, the float error, or the
// hardware. No motors, drivers disabled (GPIO 8 high). Pins: docs/architecture/hardware.md.

#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include <driver/gpio.h>
#include <driver/pulse_cnt.h>
#include <esp_heap_caps.h>
#include <esp_private/gdma.h>
#include <esp_private/periph_ctrl.h>
#include <esp_rom_gpio.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <hal/dma_types.h>
#include <hal/lcd_ll.h>
#include <hal/lcd_periph.h>
#include <soc/lcd_cam_struct.h>

namespace
{

constexpr int AXES = 3;
constexpr gpio_num_t STEP_PINS[AXES] = {GPIO_NUM_15, GPIO_NUM_6, GPIO_NUM_4};
constexpr gpio_num_t DIR_PINS[AXES] = {GPIO_NUM_16, GPIO_NUM_7, GPIO_NUM_5};
constexpr gpio_num_t DRIVER_ENABLE = GPIO_NUM_8;
constexpr gpio_num_t MARKER = GPIO_NUM_2;

// X and Z high, Y low, as in experiment 1: three distinct DIR levels on the analyser.
constexpr uint8_t DIR_BITS = (1U << 3U) | (1U << 5U);

// The ring. Size is a starting value; experiment 3 sizes it against the measured refill gap.
constexpr std::size_t BUF_BYTES = 1024;
constexpr std::size_t RING_BUFS = 64;

constexpr uint32_t LCD_SOURCE_HZ = 160000000;
constexpr uint32_t PULSE_NS = 2000;

// Axis speeds are these percentages of the move's speed, so the three STEP lines are never
// in step with each other.
constexpr uint32_t SCALE_PCT[AXES] = {100, 80, 60};

// Fixed order, mirrored in tools/analyze_exp2.py.
constexpr uint32_t CLOCKS_HZ[] = {1000000, 2000000, 4000000};
struct Move
{
    bool trapezoid;
    uint32_t speed;  // steps/s of axis X
};
constexpr Move MOVES[] = {{false, 40000}, {false, 80000}, {true, 40000}, {true, 80000}};

// ---- Ring and run state -------------------------------------------------------------------

dma_descriptor_t* g_desc = nullptr;
uint8_t* g_ring = nullptr;
gdma_channel_handle_t g_dma = nullptr;
SemaphoreHandle_t g_wake = nullptr;
pcnt_unit_handle_t g_pcnt[AXES] = {};

volatile bool g_active = false;
volatile uint32_t g_consumed = 0;   // EOF events seen
volatile uint32_t g_errors = 0;     // descriptor errors: the ring ran dry
volatile uint32_t g_min_owned = 0;  // fewest DMA-owned buffers seen when one finished
uint64_t g_next_abs = 0;            // next absolute buffer index to fill
uint32_t g_late = 0;                // pulses whose tick was already behind the buffer
uint32_t g_refills = 0;
int64_t g_fill_us_total = 0;
int64_t g_fill_us_max = 0;

struct Axis
{
    uint32_t v;        // steps/s at cruise
    uint32_t n_acc;    // accel (and decel) steps; 0 for a constant-rate move
    uint32_t n_total;  // steps in the whole move
    uint32_t k;        // next step to place, 1-based
    uint64_t next_tick;
    uint32_t carry;    // ticks of the previous buffer's last pulse still to write
};
Axis g_axis[AXES] = {};
uint32_t g_f = 0;           // step clock, Hz
uint32_t g_pulse_ticks = 0;
bool g_trap = false;
uint64_t g_start = 0;       // tick of the move's time zero
uint64_t g_end_tick = 0;    // tick of the move's last step

uint64_t roundTicks(float x)
{
    return static_cast<uint64_t>(x + 0.5F);
}

/// Tick of step j (1-based) of one axis. Closed form on time relative to the segment, float,
/// then an integer base; see tools/analyze_exp2.py for the double-precision twin.
///   accel   t = sqrt(j / v)               (a = 2v, so v^2 / 2a = v / 4 steps)
///   cruise  t = 0.5 + (j - n) / v
///   decel   t = 2.0 - sqrt((n - d) / v)   (mirror of accel; the last step lands at 2.0 s)
uint64_t stepTick(const Axis& ax, uint32_t j)
{
    const float f = static_cast<float>(g_f);
    const float v = static_cast<float>(ax.v);
    if (!g_trap) {
        return g_start + roundTicks(static_cast<float>(j) / v * f);
    }
    const uint32_t n = ax.n_acc;
    if (j <= n) {
        return g_start + roundTicks(std::sqrt(static_cast<float>(j) / v) * f);
    }
    if (j <= n + ax.v) {
        return g_start + g_f / 2 + roundTicks(static_cast<float>(j - n) / v * f);
    }
    const uint32_t d = j - n - ax.v;
    return g_start + 2ULL * g_f - roundTicks(std::sqrt(static_cast<float>(n - d) / v) * f);
}

void setupAxes(uint32_t clock_hz, const Move& move)
{
    g_f = clock_hz;
    g_trap = move.trapezoid;
    g_pulse_ticks = static_cast<uint32_t>(static_cast<uint64_t>(PULSE_NS) * clock_hz / 1000000000ULL);
    g_start = clock_hz / 50;  // 20 ms of idle first, so the ring is primed before step 1
    for (int a = 0; a < AXES; ++a) {
        Axis& ax = g_axis[a];
        ax.v = move.speed * SCALE_PCT[a] / 100;
        ax.n_acc = g_trap ? ax.v / 4 : 0;
        ax.n_total = g_trap ? 2 * ax.n_acc + ax.v : ax.v;
        ax.k = 1;
        ax.carry = 0;
        ax.next_tick = stepTick(ax, 1);
    }
    g_end_tick = g_start + (g_trap ? 2ULL * clock_hz : static_cast<uint64_t>(clock_hz));
}

void fillBuffer(uint64_t abs_index, uint8_t* buf)
{
    const uint64_t b0 = abs_index * BUF_BYTES;
    const uint64_t b1 = b0 + BUF_BYTES;
    std::memset(buf, DIR_BITS, BUF_BYTES);
    for (int a = 0; a < AXES; ++a) {
        Axis& ax = g_axis[a];
        const uint8_t bit = static_cast<uint8_t>(1U << a);
        if (ax.carry != 0) {
            const uint32_t n = ax.carry < BUF_BYTES ? ax.carry : static_cast<uint32_t>(BUF_BYTES);
            for (uint32_t i = 0; i < n; ++i) {
                buf[i] |= bit;
            }
            ax.carry -= n;
        }
        while (ax.k <= ax.n_total && ax.next_tick < b1) {
            const uint64_t s = ax.next_tick;
            if (s < b0) {
                ++g_late;  // the buffer for this tick was already gone
            } else {
                const uint64_t e = s + g_pulse_ticks;
                const uint64_t stop = e < b1 ? e : b1;
                for (uint64_t t = s; t < stop; ++t) {
                    buf[t - b0] |= bit;
                }
                if (e > b1) {
                    ax.carry = static_cast<uint32_t>(e - b1);
                }
            }
            ++ax.k;
            ax.next_tick = (ax.k <= ax.n_total) ? stepTick(ax, ax.k) : UINT64_MAX;
        }
    }
}

/// Hands every buffer the DMA has finished back to it, refilled. Returns how many.
uint32_t refill()
{
    uint32_t done = 0;
    for (;;) {
        const std::size_t slot = static_cast<std::size_t>(g_next_abs % RING_BUFS);
        volatile dma_descriptor_t* d = &g_desc[slot];
        if (d->dw0.owner != DMA_DESCRIPTOR_BUFFER_OWNER_CPU) {
            break;
        }
        fillBuffer(g_next_abs, g_ring + slot * BUF_BYTES);
        __sync_synchronize();  // the data must be visible before the DMA can own it
        d->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        ++g_next_abs;
        ++done;
    }
    return done;
}

// ---- Callbacks and filler task ------------------------------------------------------------

bool onEof(gdma_channel_handle_t, gdma_event_data_t*, void*)
{
    g_consumed = g_consumed + 1U;
    uint32_t owned = 0;
    for (std::size_t i = 0; i < RING_BUFS; ++i) {
        if (g_desc[i].dw0.owner == DMA_DESCRIPTOR_BUFFER_OWNER_DMA) {
            ++owned;
        }
    }
    if (owned < g_min_owned) {
        g_min_owned = owned;
    }
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(g_wake, &woken);
    return woken == pdTRUE;
}

bool onDescrErr(gdma_channel_handle_t, gdma_event_data_t*, void*)
{
    g_errors = g_errors + 1U;
    return false;
}

void fillerTask(void*)
{
    for (;;) {
        xSemaphoreTake(g_wake, portMAX_DELAY);
        if (!g_active) {
            continue;
        }
        const int64_t t0 = esp_timer_get_time();
        const uint32_t n = refill();
        if (n != 0) {
            const int64_t per = (esp_timer_get_time() - t0) / static_cast<int64_t>(n);
            g_fill_us_total += per * static_cast<int64_t>(n);
            g_refills += n;
            if (per > g_fill_us_max) {
                g_fill_us_max = per;
            }
        }
    }
}

// ---- Peripheral setup (same configuration as experiment 1) --------------------------------

bool findDividers(uint32_t wanted_hz, uint32_t& div_num, uint32_t& prescale)
{
    for (uint32_t d = 2; d <= 256; ++d) {
        if (LCD_SOURCE_HZ % d != 0 || (LCD_SOURCE_HZ / d) % wanted_hz != 0) {
            continue;
        }
        const uint32_t p = (LCD_SOURCE_HZ / d) / wanted_hz;
        if (p >= 1 && p <= 64) {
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
    cfg.mode = GPIO_MODE_INPUT_OUTPUT;
    gpio_config(&cfg);
    esp_rom_gpio_connect_out_signal(pin, static_cast<uint32_t>(signal), false, false);
}

void configureLcd(uint32_t div_num, uint32_t prescale)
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
    lcd_ll_enable_output_always_on(&LCD_CAM, true);
    lcd_ll_set_phase_cycles(&LCD_CAM, 0, 0, 1);
    lcd_ll_enable_auto_next_frame(&LCD_CAM, false);
    lcd_ll_fifo_reset(&LCD_CAM);
    lcd_ll_reset(&LCD_CAM);
}

void setupOnce()
{
    gpio_config_t cfg{};
    cfg.pin_bit_mask = (1ULL << static_cast<uint32_t>(DRIVER_ENABLE)) |
                       (1ULL << static_cast<uint32_t>(MARKER));
    cfg.mode = GPIO_MODE_OUTPUT;
    gpio_config(&cfg);
    gpio_set_level(DRIVER_ENABLE, 1);
    gpio_set_level(MARKER, 0);

    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_config_t unit_cfg{};
        unit_cfg.low_limit = -1;
        unit_cfg.high_limit = 32767;
        unit_cfg.flags.accum_count = 1;  // 120,000 steps overflow a 16-bit counter
        ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &g_pcnt[a]));
        pcnt_chan_config_t chan_cfg{};
        chan_cfg.edge_gpio_num = STEP_PINS[a];
        chan_cfg.level_gpio_num = -1;
        pcnt_channel_handle_t chan = nullptr;
        ESP_ERROR_CHECK(pcnt_new_channel(g_pcnt[a], &chan_cfg, &chan));
        ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_HOLD));
        // Accumulation needs the overflow interrupt, which the driver raises from the watch
        // points. Without them the count wrapped at 32767 in the first run of this experiment.
        ESP_ERROR_CHECK(pcnt_unit_add_watch_point(g_pcnt[a], unit_cfg.high_limit));
        ESP_ERROR_CHECK(pcnt_unit_add_watch_point(g_pcnt[a], unit_cfg.low_limit));
        ESP_ERROR_CHECK(pcnt_unit_enable(g_pcnt[a]));
        ESP_ERROR_CHECK(pcnt_unit_clear_count(g_pcnt[a]));
        ESP_ERROR_CHECK(pcnt_unit_start(g_pcnt[a]));
    }

    const soc_lcd_i80_signal_desc_t& sig = soc_lcd_i80_signals[0];
    for (int a = 0; a < AXES; ++a) {
        routeOutput(STEP_PINS[a], sig.data_sigs[a]);
        routeOutput(DIR_PINS[a], sig.data_sigs[AXES + a]);
    }

    g_wake = xSemaphoreCreateBinary();
    g_desc = static_cast<dma_descriptor_t*>(
        heap_caps_calloc(RING_BUFS, sizeof(dma_descriptor_t), MALLOC_CAP_DMA));
    g_ring = static_cast<uint8_t*>(heap_caps_calloc(RING_BUFS * BUF_BYTES, 1, MALLOC_CAP_DMA));
    assert(g_desc != nullptr && g_ring != nullptr);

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

    xTaskCreatePinnedToCore(fillerTask, "filler", 4096, nullptr, configMAX_PRIORITIES - 2, nullptr,
                            1);
}

// ---- One run ------------------------------------------------------------------------------

void linkRing()
{
    for (std::size_t i = 0; i < RING_BUFS; ++i) {
        g_desc[i].dw0.size = BUF_BYTES;
        g_desc[i].dw0.length = BUF_BYTES;
        g_desc[i].dw0.suc_eof = 1;  // an EOF per buffer wakes the filler; the chain goes on
        g_desc[i].dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_CPU;
        g_desc[i].buffer = g_ring + i * BUF_BYTES;
        g_desc[i].next = &g_desc[(i + 1) % RING_BUFS];
    }
}

void runMove(int index, uint32_t clock_hz, const Move& move)
{
    uint32_t div_num = 0;
    uint32_t prescale = 0;
    findDividers(clock_hz, div_num, prescale);
    configureLcd(div_num, prescale);
    setupAxes(clock_hz, move);
    linkRing();
    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_clear_count(g_pcnt[a]);
    }

    g_consumed = 0;
    g_errors = 0;
    g_min_owned = RING_BUFS;
    g_late = 0;
    g_refills = 0;
    g_fill_us_total = 0;
    g_fill_us_max = 0;
    g_next_abs = 0;
    xSemaphoreTake(g_wake, 0);

    // Prime: the whole ring is filled before the stream starts.
    refill();
    const uint64_t primed = g_next_abs;
    g_refills = 0;
    g_active = true;

    gpio_set_level(MARKER, 1);
    gdma_reset(g_dma);
    ESP_ERROR_CHECK(gdma_start(g_dma, reinterpret_cast<intptr_t>(&g_desc[0])));
    const int64_t t0 = esp_timer_get_time();
    lcd_ll_start(&LCD_CAM);

    const uint64_t stop_after = (g_end_tick + clock_hz / 50) / BUF_BYTES + 2;
    const int64_t deadline = t0 + 8000000;
    while (g_consumed < stop_after && g_errors == 0 && esp_timer_get_time() < deadline) {
        vTaskDelay(1);
    }
    g_active = false;
    lcd_ll_stop(&LCD_CAM);
    gdma_stop(g_dma);
    gpio_set_level(MARKER, 0);

    int counts[AXES] = {};
    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_get_count(g_pcnt[a], &counts[a]);
    }

    std::printf("RUN %d: %" PRIu32 " Hz, %s, X %" PRIu32 " steps/s\n", index, clock_hz,
                move.trapezoid ? "trapezoid" : "constant", move.speed);
    std::printf("  ring %u x %u B = %u B, lookahead %.1f ms; primed %u buffers\n",
                static_cast<unsigned>(RING_BUFS), static_cast<unsigned>(BUF_BYTES),
                static_cast<unsigned>(RING_BUFS * BUF_BYTES),
                static_cast<double>(RING_BUFS * BUF_BYTES) * 1000.0 / clock_hz,
                static_cast<unsigned>(primed));
    std::printf("  EOF %" PRIu32 ", refills %" PRIu32 ", descr_err %" PRIu32 ", late pulses %" PRIu32
                "\n",
                g_consumed, g_refills, g_errors, g_late);
    std::printf("  fewest DMA-owned buffers at an EOF: %" PRIu32 " (%.1f ms)\n", g_min_owned,
                static_cast<double>(g_min_owned) * BUF_BYTES * 1000.0 / clock_hz);
    std::printf("  refill per buffer: mean %.1f us, max %lld us (buffer lasts %.0f us)\n",
                g_refills ? static_cast<double>(g_fill_us_total) / g_refills : 0.0,
                static_cast<long long>(g_fill_us_max),
                static_cast<double>(BUF_BYTES) * 1.0e6 / clock_hz);
    const char* name = "XYZ";
    for (int a = 0; a < AXES; ++a) {
        std::printf("  %c: v %6" PRIu32 " expected %6" PRIu32 " PCNT %6d  %s\n", name[a],
                    g_axis[a].v, g_axis[a].n_total, counts[a],
                    static_cast<uint32_t>(counts[a]) == g_axis[a].n_total ? "ok" : "MISMATCH");
    }
    std::fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(700));
}

void experimentTask(void*)
{
    setupOnce();
    std::printf("\n=== step-generation experiment 2: ring and edge accuracy ===\n");
    std::printf("DRIVER_ENABLE (GPIO 8) held high: drivers disabled. No motors.\n");
    std::printf("analyser map: D0 STEP_X D1 DIR_X D2 STEP_Y D3 DIR_Y D4 STEP_Z D5 DIR_Z D6 EN D7 marker\n");
    std::printf("capture starts in 10 s; the marker is high for each run\n");
    std::fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(10000));

    int index = 0;
    for (const uint32_t clock_hz : CLOCKS_HZ) {
        for (const Move& move : MOVES) {
            runMove(index++, clock_hz, move);
        }
    }
    std::printf("\n=== experiment 2 complete; reset the board to run again ===\n");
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
    xTaskCreatePinnedToCore(experimentTask, "exp2", 8192, nullptr, 5, nullptr, 0);
}
