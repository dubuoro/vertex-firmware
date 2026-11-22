// Step-generation spike, experiment 3 (issue #12): the ring of experiment 2 under load.
// Throwaway.
//
// The fill path runs in the GDMA end-of-buffer interrupt on core 1, entirely from IRAM and
// internal RAM, so a flash operation on core 0 cannot stall it. Core 0 carries everything
// else: a WiFi station joined to a router, an HTTP server, UDP and TCP sinks, a CAN node at
// saturation, PSRAM copies, and (selectable) NVS writes. A load script on the PC floods the
// network side (tools/load_pc.py, run on the PC over Ethernet) and tells the board to start (GET /go).
//
// Questions: does the ring ever run dry, how far does the lookahead fall, how much of core 1
// does the fill path use, and do the edges keep their accuracy under load?
//
// CAN: the node runs in self-test mode (no acknowledgement needed) and transmits on the real
// pins. The toolhead must be disconnected from the CAN bus or unpowered for these runs.
// No motors; DRIVER_ENABLE (GPIO 8) held high. Pins: docs/architecture/hardware.md.
//
// Plans (compile-time, -DPLAN): 1 short phases, 2 accuracy under load, 3 soak at R,
// 4 soak at the stress rate, 5 cost and RAM beside the network stack (experiment 5 of #12: the
// stress rate and 110,000 steps/s, the rate at which 30% of core 1 was extrapolated). -DSOAK_S
// sets the soak length. Internal RAM is printed at each stage of the start-up and after every
// phase (printHeap).

#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_task_wdt.h>
#include <driver/gptimer.h>
#include <driver/pulse_cnt.h>
#include <driver/uart.h>
#include <driver/rmt_tx.h>
#include <driver/sdspi_host.h>
#include <driver/spi_common.h>
#include <esp_intr_alloc.h>
#include <esp_vfs_fat.h>
#include <sdmmc_cmd.h>
#include <esp_attr.h>
#include <esp_cpu.h>
#include <esp_event.h>
#include <esp_heap_caps.h>
#include <esp_http_server.h>
#if PLAN == 12
#include "moonraker.hpp"
#endif
#include <esp_log.h>
#include <esp_netif.h>
#include <esp_private/gdma.h>
#include <esp_private/periph_ctrl.h>
#include <esp_rom_gpio.h>
#include <esp_timer.h>
#include <esp_twai.h>
#include <esp_twai_onchip.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>
#include <freertos/task.h>
#include <hal/dma_types.h>
#include <hal/lcd_ll.h>
#include <hal/lcd_periph.h>
#include <lwip/sockets.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <soc/lcd_cam_struct.h>

#include "wifi_credentials.h"

#ifndef PLAN
#define PLAN 1
#endif
#ifndef SOAK_S
#define SOAK_S 1800
#endif
// 0: the fill runs in the end-of-buffer interrupt (integer maths only). 1: the interrupt wakes a
// task on core 1 that does the fill, so the float solver can be used.
#ifndef FILL_TASK
#define FILL_TASK 0
#endif
// Experiment 7A+ of #12 (-DEXP7=1, plan 7): no network; the TMC2209 step counter is read over the
// UART around each phase and compared with the PCNT, and UART traffic runs beside the stream.
#ifndef EXP7
#define EXP7 0
#endif
// Experiment 8 of #22 (-DEXP8=1, plan 9): every main-board subsystem together with the step stream.
#ifndef EXP8
#define EXP8 0
#endif

namespace
{

constexpr int AXES = 3;
constexpr gpio_num_t STEP_PINS[AXES] = {GPIO_NUM_15, GPIO_NUM_6, GPIO_NUM_4};
constexpr gpio_num_t DIR_PINS[AXES] = {GPIO_NUM_16, GPIO_NUM_7, GPIO_NUM_5};
constexpr gpio_num_t DRIVER_ENABLE = GPIO_NUM_8;
constexpr gpio_num_t MARKER = GPIO_NUM_2;
constexpr gpio_num_t CAN_TX = GPIO_NUM_14;
constexpr gpio_num_t CAN_RX = GPIO_NUM_21;

constexpr uint8_t DIR_BITS = (1U << 3U) | (1U << 5U);  // X and Z high, as before

// Step clock fixed at 2 MHz (issue #12). Ring size is the experiment's
// starting value: 64 x 1 KB = 32.8 ms of lookahead at 2 MHz.
constexpr uint32_t STEP_CLOCK_HZ = 2000000;
constexpr uint32_t PULSE_TICKS = 4;  // 2 us
constexpr std::size_t BUF_BYTES = 1024;
constexpr std::size_t RING_BUFS = 64;
constexpr uint32_t CPU_MHZ = 240;

constexpr uint32_t LCD_SOURCE_HZ = 160000000;

// The CAN load is off: in this configuration (toolhead off the bus) the TWAI node goes
// bus-off after a few frames and the IDF 6.0.1 driver then asserts, which reboots the board.
// That belongs to the CAN spike (see the issue linked from #12). Build with -DEXP3_CAN=1 to
// try it again.
#ifndef EXP3_CAN
#define EXP3_CAN 0
#endif
constexpr uint8_t LOAD_CAN = EXP3_CAN ? 1 : 0;
constexpr uint8_t LOAD_PSRAM = 2;
constexpr uint8_t LOAD_FLASH = 4;
constexpr uint8_t LOAD_UART = 8;
constexpr uint8_t LOAD_SG = 16;  // experiment 7B: StallGuard of X polled during the phase

struct Phase
{
    const char* name;
    bool trapezoid;
    bool scaled;       // axis speeds 100/80/60 % (trapezoid, as experiment 2) instead of equal
    uint32_t speed;    // steps/s of axis X
    uint32_t seconds;  // constant-rate moves only; a trapezoid lasts 2 s
    uint8_t loads;
    uint8_t axes = 7;         // bit per axis that steps; the others stay still (experiment 7A+)
    bool drivers_on = false;  // DRIVER_ENABLE low during the phase (experiment 7A+)
    uint8_t dir_bits = DIR_BITS;  // DIR lanes of the stream (experiment 7B)
    bool release = true;          // DRIVER_ENABLE goes high at the end (false keeps the motor held)
    uint32_t stop_at_ms = 0;      // e-stop this long after the start, 0: run to the end
    uint32_t pause_after_ms = 0;  // wait this long after the phase, for a look at the shaft (7B)
    uint32_t window = RING_BUFS;  // buffers the fill commits ahead of the DMA (homing mode, #32)
};

#if PLAN == 1
constexpr Phase PHASES[] = {
    {"R, network load only", false, false, 40000, 20, 0},
    {"R + PSRAM", false, false, 40000, 20, LOAD_CAN | LOAD_PSRAM},
    {"stress rate + PSRAM", false, false, 80000, 20, LOAD_CAN | LOAD_PSRAM},
    // Last on purpose: in the first run the network stopped receiving during this phase and
    // did not come back, so anything after it ran without the network load.
    {"R + PSRAM + NVS writes", false, false, 40000, 20,
     LOAD_CAN | LOAD_PSRAM | LOAD_FLASH},
};
#elif PLAN == 2
constexpr Phase PHASES[] = {
    {"warm-up", false, false, 40000, 5, LOAD_CAN | LOAD_PSRAM},
    {"trapezoid under load 1", true, true, 40000, 2, LOAD_CAN | LOAD_PSRAM},
    {"trapezoid under load 2", true, true, 40000, 2, LOAD_CAN | LOAD_PSRAM},
    {"trapezoid under load 3", true, true, 40000, 2, LOAD_CAN | LOAD_PSRAM},
};
#elif PLAN == 3
constexpr Phase PHASES[] = {
    {"soak at R + PSRAM", false, false, 40000, SOAK_S, LOAD_CAN | LOAD_PSRAM},
};
#elif PLAN == 7
// Step counts are not multiples of the counter's cycle (a count of 100,000 steps at 1/8 is exactly
// 3,125 cycles and would read as zero). Drivers disabled throughout: nothing can move.
constexpr Phase PHASES[] = {
    {"X only, drivers disabled", false, false, 20001, 5, 0, 1},
    {"Y only, drivers disabled", false, false, 20001, 5, 0, 2},
    {"Z only, drivers disabled", false, false, 20001, 5, 0, 4},
    {"all three at R, drivers disabled", false, false, 40003, 5, 0, 7},
    {"all three at R with UART traffic", false, false, 40003, 5, LOAD_UART, 7},
    {"all three at the stress rate", false, false, 80003, 5, 0, 7},
};
#elif PLAN == 9
// Experiment 8 (#22): 30 minutes at R with every subsystem running (the load tasks start by
// themselves; the phase only gates the CAN chain).
constexpr Phase PHASES[] = {
    {"soak at R, every subsystem", false, false, 40000, SOAK_S, LOAD_CAN},
};
#elif PLAN == 8
// Experiment 7B (#12): the motor of X, loose on the bench, out and back in trapezoids. The step
// counts (1.5 v, rounded by the generator) are not multiples of 32, so the MSCNT difference is not
// zero. The driver stays enabled between the two phases of a pair (the motor holds its position).
constexpr uint8_t DIR_OUT = DIR_BITS;                      // X high
constexpr uint8_t DIR_BACK = DIR_BITS & ~(1U << 3U);       // X low
constexpr Phase PHASES[] = {
    {"X out, peak 802 steps/s", true, false, 802, 2, LOAD_SG, 1, true, DIR_OUT, false, 0},
    {"X back, peak 802 steps/s", true, false, 802, 2, LOAD_SG, 1, true, DIR_BACK, true, 0, 12000},
    {"X out, peak 3202 steps/s", true, false, 3202, 2, LOAD_SG, 1, true, DIR_OUT, false, 0},
    {"X back, peak 3202 steps/s", true, false, 3202, 2, LOAD_SG, 1, true, DIR_BACK, true, 0, 12000},
    {"X out, peak 6402 steps/s", true, false, 6402, 2, LOAD_SG, 1, true, DIR_OUT, false, 0},
    {"X back, peak 6402 steps/s", true, false, 6402, 2, LOAD_SG, 1, true, DIR_BACK, true, 0, 12000},
    {"X out, peak 9602 steps/s", true, false, 9602, 2, LOAD_SG, 1, true, DIR_OUT, false, 0},
    {"X back, peak 9602 steps/s", true, false, 9602, 2, LOAD_SG, 1, true, DIR_BACK, true, 0, 12000},
    {"X out, peak 12802 steps/s", true, false, 12802, 2, LOAD_SG, 1, true, DIR_OUT, false, 0},
    {"X back, peak 12802 steps/s", true, false, 12802, 2, LOAD_SG, 1, true, DIR_BACK, true, 0, 12000},
    {"X out, peak 19202 steps/s", true, false, 19202, 2, LOAD_SG, 1, true, DIR_OUT, false, 0},
    {"X back, peak 19202 steps/s", true, false, 19202, 2, LOAD_SG, 1, true, DIR_BACK, true, 0, 12000},
    {"X e-stop 1 s in, peak 6402 steps/s", true, false, 6402, 2, LOAD_SG, 1, true, DIR_OUT, true, 1000},
};
#elif PLAN == 10
// Homing window of #32: the fill commits only `window` buffers ahead instead of the whole ring, under
// the network and PSRAM load, at R on three axes (the largest fill). The last phase has a window of
// 1, which the DMA cannot keep (it fetches the next descriptor at the end of a buffer), to see what
// an underrun does: the descriptor error must stop the stream with no step replayed.
constexpr Phase PHASES[] = {
    {"window 8", false, false, 40000, 30, LOAD_CAN | LOAD_PSRAM, 7, false, DIR_BITS, true, 0, 0, 8},
    {"window 4", false, false, 40000, 30, LOAD_CAN | LOAD_PSRAM, 7, false, DIR_BITS, true, 0, 0, 4},
    {"window 3", false, false, 40000, 30, LOAD_CAN | LOAD_PSRAM, 7, false, DIR_BITS, true, 0, 0, 3},
    {"window 2", false, false, 40000, 30, LOAD_CAN | LOAD_PSRAM, 7, false, DIR_BITS, true, 0, 0, 2},
    {"window 1 (expected underrun)", false, false, 40000, 10, LOAD_CAN | LOAD_PSRAM, 7, false, DIR_BITS, true, 0, 0, 1},
};
#elif PLAN == 11
// Fail-safe of #26: one stream of 60 s at R, no network load; what the outputs do is set by /go.
constexpr Phase PHASES[] = {
    {"stream for the hang test", false, false, 40000, 60, 0},
};
#elif PLAN == 12
// Moonraker subset of #27: one stream at R on three axes while Mainsail clients are connected to the API on the
// board (src/exp3/moonraker.cpp). The length is long enough to open and close clients by hand.
#ifndef MR_SECONDS
#define MR_SECONDS 900
#endif
constexpr Phase PHASES[] = {
    {"stream beside the Moonraker clients", false, false, 40000, MR_SECONDS, 0},
};
#elif PLAN == 5
constexpr Phase PHASES[] = {
    {"R + PSRAM", false, false, 40000, 20, LOAD_CAN | LOAD_PSRAM},
    {"stress rate + PSRAM", false, false, 80000, 20, LOAD_CAN | LOAD_PSRAM},
    {"110,000 steps/s + PSRAM", false, false, 110000, 20, LOAD_CAN | LOAD_PSRAM},
};
#else
constexpr Phase PHASES[] = {
    {"soak at 2R + PSRAM", false, false, 80000, SOAK_S, LOAD_CAN | LOAD_PSRAM},
};
#endif

// ---- Shared state -------------------------------------------------------------------------

void printHeap(const char* stage);

dma_descriptor_t* g_desc = nullptr;
uint8_t* g_ring = nullptr;
gdma_channel_handle_t g_dma = nullptr;
pcnt_unit_handle_t g_pcnt[AXES] = {};

volatile uint32_t g_consumed = 0;
volatile uint32_t g_errors = 0;
volatile uint32_t g_late = 0;
volatile uint32_t g_min_owned = 0;
volatile uint32_t g_window = RING_BUFS;  // buffers committed ahead of the DMA
volatile uint32_t g_dt_max = 0;  // longest gap between two end-of-buffer interrupts, cycles
volatile uint32_t g_dt_min = 0;
volatile uint32_t g_dt_max_beat = 0;  // the same since the last 10 s console line, cycles
volatile uint32_t g_isr_max = 0;  // longest interrupt, cycles
volatile uint64_t g_isr_cycles = 0;
volatile uint64_t g_isr_cycles_at_end = 0;  // fill cost up to the last step, before the idle tail
volatile int64_t g_t_first_us = 0;
volatile int64_t g_t_end_us = 0;
volatile uint32_t g_active_eofs = 0;
volatile uint32_t g_entry_cycle = 0;
volatile uint32_t g_wake_max = 0;  // fill in a task: longest wait from interrupt to refill start
TaskHandle_t g_filler = nullptr;
volatile uint32_t g_last_entry = 0;
uint64_t g_next_abs = 0;

struct Axis
{
    uint32_t v;
    uint32_t n_acc;
    uint32_t n_total;
    uint32_t k;
    uint64_t next_tick;
    uint32_t carry;
    // constant rate: exact integer stepping, tick_j = base + floor((j * f + v / 2) / v)
    uint32_t q;
    uint32_t r;
    uint32_t rem;
    uint64_t cum;
    uint64_t base;
    float inv_v;
};
Axis g_axis[AXES] = {};
bool g_trap = false;
uint64_t g_start = 0;
uint64_t g_end_tick = 0;

volatile uint8_t g_loads = 0;
volatile bool g_go = false;
#if EXP7
volatile uint8_t g_dir_bits = DIR_BITS;
#endif
volatile uint32_t g_udp_bytes = 0;
volatile uint32_t g_tcp_bytes = 0;
volatile uint32_t g_http_requests = 0;
volatile uint32_t g_can_frames = 0;
volatile uint32_t g_can_failures = 0;
volatile uint32_t g_can_busoff = 0;
volatile uint32_t g_psram_mb = 0;
volatile uint32_t g_nvs_commits = 0;

// ---- Fill path: IRAM and internal RAM only ------------------------------------------------

float IRAM_ATTR iramSqrt(float x)
{
    if (x <= 0.0F) {
        return 0.0F;
    }
    union
    {
        float f;
        uint32_t i;
    } u{x};
    u.i = 0x1FBD1DF5U + (u.i >> 1U);
    float y = u.f;
    y = 0.5F * (y + x / y);
    y = 0.5F * (y + x / y);
    y = 0.5F * (y + x / y);
    return y;
}

uint64_t IRAM_ATTR roundTicks(float x)
{
    return static_cast<uint64_t>(x + 0.5F);
}

/// Advances one axis to its next step. Constant rate is integer-exact over any length;
/// the trapezoid uses float on segment-relative time like experiment 2.
void IRAM_ATTR advance(Axis& ax)
{
    ++ax.k;
    if (ax.k > ax.n_total) {
        ax.next_tick = UINT64_MAX;
        return;
    }
    if (!g_trap) {
        ax.cum += ax.q;
        ax.rem += ax.r;
        if (ax.rem >= ax.v) {
            ax.rem -= ax.v;
            ++ax.cum;
        }
        ax.next_tick = ax.base + ax.cum;
        return;
    }
    const float f = static_cast<float>(STEP_CLOCK_HZ);
    const uint32_t j = ax.k;
    const uint32_t n = ax.n_acc;
    if (j <= n) {
        ax.next_tick = g_start + roundTicks(iramSqrt(static_cast<float>(j) * ax.inv_v) * f);
    } else if (j <= n + ax.v) {
        ax.next_tick = g_start + STEP_CLOCK_HZ / 2 +
                       roundTicks(static_cast<float>(j - n) * ax.inv_v * f);
    } else {
        const uint32_t d = j - n - ax.v;
        ax.next_tick = g_start + 2ULL * STEP_CLOCK_HZ -
                       roundTicks(iramSqrt(static_cast<float>(n - d) * ax.inv_v) * f);
    }
}

void IRAM_ATTR fillBuffer(uint64_t abs_index, uint8_t* buf)
{
    const uint64_t b0 = abs_index * BUF_BYTES;
    const uint64_t b1 = b0 + BUF_BYTES;
    uint32_t* w = reinterpret_cast<uint32_t*>(buf);
#if EXP7
    const uint32_t pattern = g_dir_bits * 0x01010101U;
#else
    const uint32_t pattern = DIR_BITS * 0x01010101U;
#endif
    for (std::size_t i = 0; i < BUF_BYTES / 4; ++i) {
        w[i] = pattern;
    }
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
                g_late = g_late + 1U;
            } else {
                const uint64_t e = s + PULSE_TICKS;
                const uint64_t stop = e < b1 ? e : b1;
                for (uint64_t t = s; t < stop; ++t) {
                    buf[t - b0] |= bit;
                }
                if (e > b1) {
                    ax.carry = static_cast<uint32_t>(e - b1);
                }
            }
            advance(ax);
        }
    }
}

uint32_t IRAM_ATTR refill()
{
    uint32_t done = 0;
    for (;;) {
        // The buffers the DMA owns are the ones filled and not yet played; with the window at the
        // whole ring this is the owner test below.
        if (g_next_abs - g_consumed >= g_window) {
            break;
        }
        const std::size_t slot = static_cast<std::size_t>(g_next_abs % RING_BUFS);
        volatile dma_descriptor_t* d = &g_desc[slot];
        if (d->dw0.owner != DMA_DESCRIPTOR_BUFFER_OWNER_CPU) {
            break;
        }
        fillBuffer(g_next_abs, g_ring + slot * BUF_BYTES);
        __sync_synchronize();
        d->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        ++g_next_abs;
        ++done;
    }
    return done;
}

bool IRAM_ATTR onEof(gdma_channel_handle_t, gdma_event_data_t*, void*)
{
    const uint32_t t0 = esp_cpu_get_cycle_count();
    if (g_last_entry != 0) {
        const uint32_t dt = t0 - g_last_entry;
        if (dt > g_dt_max) {
            g_dt_max = dt;
        }
        if (dt > g_dt_max_beat) {
            g_dt_max_beat = dt;
        }
        if (dt < g_dt_min) {
            g_dt_min = dt;
        }
    }
    if (g_last_entry == 0) {
        g_t_first_us = esp_timer_get_time();
    }
    g_last_entry = t0;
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
#if FILL_TASK
    // The fill needs the FPU (trapezoid), which an interrupt may not use on this core: the
    // first accuracy run took a coprocessor exception here. The interrupt only wakes a task.
    g_entry_cycle = t0;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(g_filler, &woken);
    return woken == pdTRUE;
#else
    refill();
    const uint32_t spent = esp_cpu_get_cycle_count() - t0;
    g_isr_cycles = g_isr_cycles + spent;
    if (g_consumed == g_active_eofs) {
        g_isr_cycles_at_end = g_isr_cycles;
        g_t_end_us = esp_timer_get_time();
    }
    if (spent > g_isr_max) {
        g_isr_max = spent;
    }
    return false;
#endif
}

#if FILL_TASK
void IRAM_ATTR fillerTask(void*)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const uint32_t t0 = esp_cpu_get_cycle_count();
        const uint32_t wake = t0 - g_entry_cycle;
        if (wake > g_wake_max) {
            g_wake_max = wake;
        }
        refill();
        const uint32_t spent = esp_cpu_get_cycle_count() - t0;
        g_isr_cycles = g_isr_cycles + spent;
        if (g_consumed >= g_active_eofs && g_isr_cycles_at_end == 0) {
            g_isr_cycles_at_end = g_isr_cycles;
            g_t_end_us = esp_timer_get_time();
        }
        if (spent > g_isr_max) {
            g_isr_max = spent;
        }
    }
}
#endif

bool IRAM_ATTR onDescrErr(gdma_channel_handle_t, gdma_event_data_t*, void*)
{
    g_errors = g_errors + 1U;
    return false;
}

// ---- Setup of the generator for one phase -------------------------------------------------

void setupAxes(const Phase& ph)
{
    static const uint32_t SCALE_PCT[AXES] = {100, 80, 60};
    static const uint32_t OFFSET_TICKS[AXES] = {0, 3, 7};
    g_trap = ph.trapezoid;
#if EXP7
    g_dir_bits = ph.dir_bits;
#endif
    g_start = STEP_CLOCK_HZ / 50;  // 20 ms of idle first
    for (int a = 0; a < AXES; ++a) {
        Axis& ax = g_axis[a];
        ax.v = ph.scaled ? ph.speed * SCALE_PCT[a] / 100 : ph.speed;
        ax.n_acc = ph.trapezoid ? ax.v / 4 : 0;
        ax.n_total = ph.trapezoid ? 2 * ax.n_acc + ax.v : ax.v * ph.seconds;
        if ((ph.axes & (1U << a)) == 0) {
            ax.n_total = 0;  // an axis that does not step in this phase
        }
        ax.carry = 0;
        ax.k = 0;
        ax.q = STEP_CLOCK_HZ / ax.v;
        ax.r = STEP_CLOCK_HZ % ax.v;
        ax.rem = ax.v / 2;
        ax.cum = 0;
        ax.base = g_start + (ph.trapezoid ? 0 : OFFSET_TICKS[a]);
        ax.inv_v = 1.0F / static_cast<float>(ax.v);
        // First step: the generic advance() takes k from 0 to 1.
        advance(ax);
    }
    g_end_tick = g_start + (ph.trapezoid ? 2ULL * STEP_CLOCK_HZ
                                         : static_cast<uint64_t>(STEP_CLOCK_HZ) * ph.seconds);
}

// ---- Loads on core 0 ----------------------------------------------------------------------

esp_err_t rootHandler(httpd_req_t* req)
{
    static char body[2048];
    std::memset(body, 'x', sizeof(body));
    g_http_requests = g_http_requests + 1U;
    httpd_resp_send(req, body, sizeof(body));
    return ESP_OK;
}

#if EXP8
// Options of the run, from the query of /go: can=0|1 (the CAN chain), stream=0|1 (the step stream),
// secs=N (how long the run lasts when the stream is off), stats=0|1 (the run-time statistics task),
// layout=0|1|2 (print path on core 0, all of it on core 1, or only the parser, planner and consumer
// on core 1). They let one build isolate which source starves core 0 or delays the fill interrupt.
volatile int g_opt_can = 1;
volatile int g_opt_stream = 1;
volatile int g_opt_secs = 120;
volatile int g_opt_stats = 1;
volatile int g_opt_layout = 2;

// E-stop latency of #22, estop=1|2 of /go: a GPTimer interrupt on core 0 or on core 1. The alarm
// fires every 7.919 ms, a prime number of microseconds, so it sweeps every phase of the 512 us fill
// interrupt and of the 1 ms tick. Only the delay from the alarm to the callback is taken, which is
// the part of an e-stop that the load on a core can lengthen; the stream is not stopped (the stop
// itself is experiment 4 of #12).
volatile int g_opt_estop = 0;
volatile int g_opt_eprio = 0;  // eprio=1..3 of /go: the interrupt level of the alarm, 0: the driver's default
volatile uint32_t g_estop_n = 0;
volatile uint32_t g_estop_max = 0;       // 10 MHz ticks
volatile uint32_t g_estop_max_beat = 0;  // the same since the last 10 s console line
volatile uint64_t g_estop_sum = 0;
volatile uint32_t g_estop_hist[6] = {};  // under 5, 10, 20, 50 and 100 us, then 100 us or more

bool IRAM_ATTR onEstopAlarm(gptimer_handle_t, const gptimer_alarm_event_data_t* ev, void*)
{
    // The alarm reloads the counter to 0, so the count the driver read on entry is the delay.
    const uint32_t d = static_cast<uint32_t>(ev->count_value);
    // Literals, not a table: a constexpr table is .rodata in flash, which a cache-safe interrupt
    // may not read (experiment 4 reset the board that way).
    const uint32_t bin = static_cast<uint32_t>((d >= 50U) + (d >= 100U) + (d >= 200U) + (d >= 500U) + (d >= 1000U));
    g_estop_hist[bin] = g_estop_hist[bin] + 1U;
    g_estop_n = g_estop_n + 1U;
    g_estop_sum = g_estop_sum + d;
    if (d > g_estop_max) {
        g_estop_max = d;
    }
    if (d > g_estop_max_beat) {
        g_estop_max_beat = d;
    }
    return false;
}

/// Runs pinned to the core that is to take the interrupt: the driver allocates it on the calling core.
void estopTimerTask(void*)
{
    gptimer_config_t tcfg{};
    tcfg.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    tcfg.direction = GPTIMER_COUNT_UP;
    tcfg.resolution_hz = 10000000;
    tcfg.intr_priority = g_opt_eprio;
    gptimer_handle_t timer = nullptr;
    ESP_ERROR_CHECK(gptimer_new_timer(&tcfg, &timer));
    gptimer_event_callbacks_t tcb{};
    tcb.on_alarm = onEstopAlarm;
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &tcb, nullptr));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    gptimer_alarm_config_t ac{};
    ac.alarm_count = 79190;
    ac.flags.auto_reload_on_alarm = true;
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &ac));
    ESP_ERROR_CHECK(gptimer_start(timer));
    std::printf("EXP8: e-stop timer interrupt on core %d, priority option %d\n", static_cast<int>(xPortGetCoreID()),
                static_cast<int>(g_opt_eprio));
    esp_intr_dump(stdout);  // shows the level the alarm interrupt was given
    vTaskDelete(nullptr);
}

void printEstop()
{
    if (g_opt_estop == 0 || g_estop_n == 0) {
        return;
    }
    std::printf("  e-stop alarm to callback: %" PRIu32 " alarms, mean %.1f us, max %.1f us (%.1f us since the last line);"
                " under 5/10/20/50/100 us and over: %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 "\n",
                g_estop_n, static_cast<double>(g_estop_sum) / 10.0 / g_estop_n, g_estop_max / 10.0,
                g_estop_max_beat / 10.0, g_estop_hist[0], g_estop_hist[1], g_estop_hist[2], g_estop_hist[3],
                g_estop_hist[4], g_estop_hist[5]);
    g_estop_max_beat = 0;
}
#endif

#if PLAN == 11
// Fail-safe of #26: what each output does when the main board hangs, until the watchdog resets it.
// /go?hang=N&at=MS&gate=G&wdt=MS. THE BED HEATER IS PHYSICALLY DISCONNECTED: GPIO 38 only drives a pin
// that the analyser reads. DRIVER_ENABLE is driven low (armed) for the stream and goes high when the stream
// ends or the board resets. The marker (GPIO 2) is high from the start of the stream and falls at the hang.
//   hang 0 none (the stream runs to its end), 1 core 1 interrupts off (the fill stops), 2 core 1 task in a
//   loop, 3 core 0 interrupts off, 4 core 0 task in a loop, 5 esp_restart(), 6 abort() (a panic).
//   gate 0 not driven, 1 GPIO held high by the CPU, 2 LEDC at 20 Hz, 50% (hardware PWM, runs without the CPU).
//   at: ms after the stream starts; wdt: the task watchdog timeout in ms, 0 keeps the configured one.
constexpr gpio_num_t BED_GATE = GPIO_NUM_38;  // external MOSFET gate, no pull-down on the built board (hardware.md)
volatile int g_hang = 0;
volatile int g_hang_at_ms = 3000;
volatile int g_gate = 1;
volatile int g_wdt_ms = 0;

void armHangOutputs()
{
    gpio_set_direction(BED_GATE, GPIO_MODE_OUTPUT);
    gpio_set_level(BED_GATE, 0);
    if (g_gate == 1) {
        gpio_set_level(BED_GATE, 1);
    } else if (g_gate == 2) {
        ledc_timer_config_t t{};
        t.speed_mode = LEDC_LOW_SPEED_MODE;
        t.duty_resolution = LEDC_TIMER_12_BIT;
        t.timer_num = LEDC_TIMER_0;
        t.freq_hz = 20;
        t.clk_cfg = LEDC_USE_XTAL_CLK;
        ESP_ERROR_CHECK(ledc_timer_config(&t));
        ledc_channel_config_t c{};
        c.gpio_num = BED_GATE;
        c.speed_mode = LEDC_LOW_SPEED_MODE;
        c.channel = LEDC_CHANNEL_0;
        c.timer_sel = LEDC_TIMER_0;
        c.duty = 2048;
        ESP_ERROR_CHECK(ledc_channel_config(&c));
    }
    gpio_set_level(DRIVER_ENABLE, 0);
    if (g_wdt_ms != 0) {
        esp_task_wdt_config_t w{};
        w.timeout_ms = static_cast<uint32_t>(g_wdt_ms);
        w.idle_core_mask = 3;
        w.trigger_panic = true;
        ESP_ERROR_CHECK(esp_task_wdt_reconfigure(&w));
    }
}

void disarmHangOutputs()
{
    if (g_gate == 2) {
        ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    }
    gpio_set_level(BED_GATE, 0);
    gpio_set_level(DRIVER_ENABLE, 1);
}

void hangTask(void*)
{
    vTaskDelay(pdMS_TO_TICKS(g_hang_at_ms));
    gpio_set_level(MARKER, 0);  // the hang starts here
    switch (g_hang) {
    case 1:
    case 3:
        portDISABLE_INTERRUPTS();
        for (;;) {
        }
    case 2:
    case 4:
        for (;;) {
        }
    case 5:
        esp_restart();
    case 6:
        abort();
    default:
        break;
    }
    vTaskDelete(nullptr);
}

void startHang()
{
    if (g_hang == 0) {
        return;
    }
    const BaseType_t core = (g_hang == 1 || g_hang == 2) ? 1 : 0;
    // Above the idle task and the network tasks, so that a loop starves them; the interrupt cases are
    // below nothing that matters, the interrupts are what is masked.
    xTaskCreatePinnedToCore(hangTask, "hang", 4096, nullptr, configMAX_PRIORITIES - 2, nullptr, core);
}
#endif

esp_err_t goHandler(httpd_req_t* req)
{
#if PLAN == 11
    {
        char query[64];
        char value[16];
        if (httpd_req_get_url_query_str(req, query, sizeof query) == ESP_OK) {
            if (httpd_query_key_value(query, "hang", value, sizeof value) == ESP_OK) {
                g_hang = atoi(value);
            }
            if (httpd_query_key_value(query, "at", value, sizeof value) == ESP_OK) {
                g_hang_at_ms = atoi(value);
            }
            if (httpd_query_key_value(query, "gate", value, sizeof value) == ESP_OK) {
                g_gate = atoi(value);
            }
            if (httpd_query_key_value(query, "wdt", value, sizeof value) == ESP_OK) {
                g_wdt_ms = atoi(value);
            }
        }
    }
#endif
#if EXP8
    char query[64];
    char value[16];
    if (httpd_req_get_url_query_str(req, query, sizeof query) == ESP_OK) {
        if (httpd_query_key_value(query, "can", value, sizeof value) == ESP_OK) {
            g_opt_can = atoi(value);
        }
        if (httpd_query_key_value(query, "stream", value, sizeof value) == ESP_OK) {
            g_opt_stream = atoi(value);
        }
        if (httpd_query_key_value(query, "secs", value, sizeof value) == ESP_OK) {
            g_opt_secs = atoi(value);
        }
        if (httpd_query_key_value(query, "stats", value, sizeof value) == ESP_OK) {
            g_opt_stats = atoi(value);
        }
        if (httpd_query_key_value(query, "layout", value, sizeof value) == ESP_OK) {
            g_opt_layout = atoi(value);
        }
        if (httpd_query_key_value(query, "estop", value, sizeof value) == ESP_OK) {
            g_opt_estop = atoi(value);
        }
        if (httpd_query_key_value(query, "eprio", value, sizeof value) == ESP_OK) {
            g_opt_eprio = atoi(value);
        }
    }
#endif
    g_go = true;
    httpd_resp_sendstr(req, "go\n");
    return ESP_OK;
}

void udpSinkTask(void*)
{
    static char buf[2048];
    const int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(5000);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    for (;;) {
        const int n = recv(s, buf, sizeof(buf), 0);
        if (n > 0) {
            g_udp_bytes = g_udp_bytes + static_cast<uint32_t>(n);
        }
    }
}

void tcpSinkTask(void*)
{
    static char buf[4096];
    const int s = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(5001);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    listen(s, 1);
    for (;;) {
        const int c = accept(s, nullptr, nullptr);
        if (c < 0) {
            continue;
        }
        for (;;) {
            const int n = recv(c, buf, sizeof(buf), 0);
            if (n <= 0) {
                break;
            }
            g_tcp_bytes = g_tcp_bytes + static_cast<uint32_t>(n);
        }
        close(c);
    }
}

#if EXP3_CAN
twai_frame_t g_can_frame{};
volatile bool g_can_chain_active = false;

bool onCanTxDone(twai_node_handle_t node, const twai_tx_done_event_data_t*, void*)
{
    g_can_frames = g_can_frames + 1U;
    if ((g_loads & LOAD_CAN) != 0 && twai_node_transmit(node, &g_can_frame, 0) == ESP_OK) {
        return false;
    }
    g_can_chain_active = false;
    return false;
}

void canTask(void*)
{
    twai_onchip_node_config_t cfg{};
    cfg.io_cfg.tx = CAN_TX;
    cfg.io_cfg.rx = CAN_RX;
    cfg.io_cfg.quanta_clk_out = GPIO_NUM_NC;
    cfg.io_cfg.bus_off_indicator = GPIO_NUM_NC;
    cfg.bit_timing.bitrate = 1000000;
    cfg.fail_retry_cnt = 0;
    cfg.tx_queue_depth = 16;
    cfg.flags.enable_self_test = 1;
    // First attempt (self-test only): the node went bus-off after a few frames, and the log
    // flood starved core 0. Loopback keeps the frames inside the controller.
    cfg.flags.enable_loopback = 1;
    twai_node_handle_t node = nullptr;
    ESP_ERROR_CHECK(twai_new_node_onchip(&cfg, &node));
    static uint8_t data[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    g_can_frame.header.id = 0x555;
    g_can_frame.header.dlc = 8;
    g_can_frame.buffer = data;
    g_can_frame.buffer_len = 8;
    // Queueing from a task raced with the transmit-done interrupt inside the driver (assert
    // "should always get frame at this moment", with the jumper in place and no bus-off), and
    // waiting for each frame from the task kept the bus at about 2% load. Chaining the next
    // frame from the transmit-done callback has no task in the loop and keeps the bus busy.
    twai_event_callbacks_t cbs{};
    cbs.on_tx_done = onCanTxDone;
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(node, &cbs, nullptr));
    ESP_ERROR_CHECK(twai_node_enable(node));
    for (;;) {
        if ((g_loads & LOAD_CAN) == 0 || g_can_chain_active) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        g_can_chain_active = true;  // the callback keeps it going until the load is switched off
        if (twai_node_transmit(node, &g_can_frame, 20) != ESP_OK) {
            g_can_chain_active = false;
            g_can_failures = g_can_failures + 1U;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

#endif  // EXP3_CAN

void psramTask(void*)
{
    constexpr std::size_t BYTES = 256 * 1024;
    uint8_t* a = static_cast<uint8_t*>(heap_caps_malloc(BYTES, MALLOC_CAP_SPIRAM));
    uint8_t* b = static_cast<uint8_t*>(heap_caps_malloc(BYTES, MALLOC_CAP_SPIRAM));
    assert(a != nullptr && b != nullptr);
    std::memset(a, 0x5A, BYTES);
    for (;;) {
        if ((g_loads & LOAD_PSRAM) == 0) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        std::memcpy(b, a, BYTES);
        std::memcpy(a, b, BYTES);
        g_psram_mb = g_psram_mb + 1U;  // 2 x 256 KB = half a megabyte, counted per round
        vTaskDelay(1);
    }
}

void nvsTask(void*)
{
    nvs_handle_t h = 0;
    ESP_ERROR_CHECK(nvs_open("spike", NVS_READWRITE, &h));
    static uint8_t blob[1500] = {};  // big enough that pages fill and sectors are erased often
    uint32_t n = 0;
    for (;;) {
        if ((g_loads & LOAD_FLASH) == 0) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        blob[0] = static_cast<uint8_t>(n++);
        if (nvs_set_blob(h, "k", blob, sizeof(blob)) == ESP_OK && nvs_commit(h) == ESP_OK) {
            g_nvs_commits = g_nvs_commits + 1U;
        }
        vTaskDelay(1);
    }
}

#if EXP8
httpd_handle_t g_httpd = nullptr;
esp_err_t wsHandler(httpd_req_t* req);
#endif
char g_ip[16] = "";
volatile bool g_have_ip = false;

void onWifiEvent(void*, esp_event_base_t base, int32_t id, void* data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        g_have_ip = false;
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t* ev = static_cast<const ip_event_got_ip_t*>(data);
        std::snprintf(g_ip, sizeof(g_ip), IPSTR, IP2STR(&ev->ip_info.ip));
        g_have_ip = true;
    }
}

void startNetwork()
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, onWifiEvent, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, onWifiEvent, nullptr));
    wifi_config_t sta{};
    std::strncpy(reinterpret_cast<char*>(sta.sta.ssid), VERTEX_WIFI_SSID, sizeof(sta.sta.ssid) - 1);
    std::strncpy(reinterpret_cast<char*>(sta.sta.password), VERTEX_WIFI_PASS,
                 sizeof(sta.sta.password) - 1);
    sta.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));  // the worst case: radio always on

    httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
    hcfg.core_id = 0;
    hcfg.max_open_sockets = 8;
    hcfg.lru_purge_enable = true;  // the first attempt ran out of sockets (accept error 23)
#if PLAN == 12
    hcfg.stack_size = 8192;  // cJSON parsing and the text of an answer are built on the stack of the server task
    hcfg.uri_match_fn = httpd_uri_match_wildcard;
#endif
    httpd_handle_t server = nullptr;
    ESP_ERROR_CHECK(httpd_start(&server, &hcfg));
    httpd_uri_t root{};
    root.uri = "/";
    root.method = HTTP_GET;
    root.handler = rootHandler;
    httpd_register_uri_handler(server, &root);
    httpd_uri_t go{};
    go.uri = "/go";
    go.method = HTTP_GET;
    go.handler = goHandler;
    httpd_register_uri_handler(server, &go);
#if PLAN == 12
    moonrakerRegister(server);  // after the others: its catch-all matches anything
#endif
#if EXP8
    g_httpd = server;
    httpd_uri_t ws{};
    ws.uri = "/ws";
    ws.method = HTTP_GET;
    ws.handler = wsHandler;
    ws.is_websocket = true;
    httpd_register_uri_handler(server, &ws);
#endif

    xTaskCreatePinnedToCore(udpSinkTask, "udp", 4096, nullptr, 5, nullptr, 0);
    xTaskCreatePinnedToCore(tcpSinkTask, "tcp", 4096, nullptr, 5, nullptr, 0);
#if EXP3_CAN
    xTaskCreatePinnedToCore(canTask, "can", 4096, nullptr, 4, nullptr, 0);
#endif
    xTaskCreatePinnedToCore(psramTask, "psram", 4096, nullptr, 3, nullptr, 0);
    xTaskCreatePinnedToCore(nvsTask, "nvs", 4096, nullptr, 6, nullptr, 0);  // above the network tasks
}

// ---- Stream peripheral (set up on core 1 so the interrupt lands there) --------------------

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

void configureLcd()
{
    uint32_t div_num = 0;
    uint32_t prescale = 0;
    findDividers(STEP_CLOCK_HZ, div_num, prescale);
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

void setupStreamCore1(void* done_task)
{
    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_config_t unit_cfg{};
        unit_cfg.low_limit = -1;
        unit_cfg.high_limit = 32767;
        unit_cfg.flags.accum_count = 1;
        ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &g_pcnt[a]));
        pcnt_chan_config_t chan_cfg{};
        chan_cfg.edge_gpio_num = STEP_PINS[a];
        chan_cfg.level_gpio_num = -1;
        pcnt_channel_handle_t chan = nullptr;
        ESP_ERROR_CHECK(pcnt_new_channel(g_pcnt[a], &chan_cfg, &chan));
        ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_HOLD));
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
#if FILL_TASK
    xTaskCreatePinnedToCore(fillerTask, "filler", 4096, nullptr, configMAX_PRIORITIES - 1,
                            &g_filler, 1);
#endif
    gdma_channel_alloc_config_t alloc{};
    // Without this the interrupt is not allocated in the cache-safe region and a flash
    // operation on core 0 blocked it for up to 25.7 ms (first NVS run of this experiment).
    alloc.flags.isr_cache_safe = 1;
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
    xTaskNotifyGive(static_cast<TaskHandle_t>(done_task));
    vTaskDelete(nullptr);
}

void linkRing()
{
    for (std::size_t i = 0; i < RING_BUFS; ++i) {
        g_desc[i].dw0.size = BUF_BYTES;
        g_desc[i].dw0.length = BUF_BYTES;
        g_desc[i].dw0.suc_eof = 1;
        g_desc[i].dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_CPU;
        g_desc[i].buffer = g_ring + i * BUF_BYTES;
        g_desc[i].next = &g_desc[(i + 1) % RING_BUFS];
    }
}

#if EXP7 || EXP8

// ---- Experiment 7A+ (#12): the TMC2209 UART beside the step stream --------------------------
//
// The drivers' step counter MSCNT (0 to 1023, a full cycle is four full steps) is read over the
// UART before and after a phase. Each step the driver sees advances it by 256 / N counts, with N
// the microsteps per step (read from CHOPCONF), in the direction DIR gives. A step lost or added
// at the driver changes the difference by one step's worth, so the difference must equal what the
// PCNT counted, modulo 1024. The phases use step counts that are not multiples of the cycle.

constexpr uart_port_t TMC_PORT = UART_NUM_1;
constexpr gpio_num_t TMC_TX = GPIO_NUM_18;
constexpr gpio_num_t TMC_RX = GPIO_NUM_17;
constexpr int TMC_DRIVERS = 3;  // addresses 0 to 2, as found by experiment 7A

constexpr uint8_t REG_IOIN = 0x06;
constexpr uint8_t REG_IFCNT = 0x02;
constexpr uint8_t REG_MSCNT = 0x6A;
constexpr uint8_t REG_CHOPCONF = 0x6C;
constexpr uint8_t REG_GCONF = 0x00;
constexpr uint8_t REG_IHOLD_IRUN = 0x10;
constexpr uint8_t REG_TSTEP = 0x12;
constexpr uint8_t REG_SG_RESULT = 0x41;
constexpr uint8_t REG_DRV_STATUS = 0x6F;
// Current scale of experiment 7B, of 31. With the internal reference (i_scale_analog off) and
// R_SENSE 0.11 ohm the full scale is about 1.77 A RMS: IRUN 15 is about 0.88 A, 17 about 0.99 A, IHOLD 8 about 0.5 A.
#ifndef TMC_IRUN
#define TMC_IRUN 15U
#endif
#ifndef TMC_IHOLD
#define TMC_IHOLD 8U
#endif
volatile uint32_t g_sg_n = 0;
volatile uint32_t g_sg_low = 0;  // samples below 32: a candidate stall
volatile uint32_t g_sg_sum = 0;
volatile uint32_t g_sg_min = 0xFFFFFFFFU;
volatile uint32_t g_sg_max = 0;
volatile uint32_t g_tstep_min = 0xFFFFFFFFU;

uint32_t g_microsteps[TMC_DRIVERS] = {};  // N per driver, from CHOPCONF
volatile uint32_t g_uart_transactions = 0;
volatile uint32_t g_uart_errors = 0;
uint32_t g_mscnt_before[TMC_DRIVERS] = {};
bool g_before_ok = false;

uint8_t tmcCrc(const uint8_t* data, std::size_t n)
{
    uint8_t crc = 0;
    for (std::size_t i = 0; i < n; ++i) {
        uint8_t byte = data[i];
        for (int j = 0; j < 8; ++j) {
            crc = static_cast<uint8_t>(((crc >> 7) ^ (byte & 1U)) != 0 ? (crc << 1) ^ 0x07U : crc << 1);
            byte = static_cast<uint8_t>(byte >> 1);
        }
    }
    return crc;
}

// Reads one register of the driver at `addr`; false on any failure (no echo, no reply, bad CRC).
bool tmcRead(uint8_t addr, uint8_t reg, uint32_t& value)
{
    uint8_t tx[4] = {0x05, addr, reg, 0};
    tx[3] = tmcCrc(tx, 3);
    uint8_t rx[12];
    uart_flush_input(TMC_PORT);
    uart_write_bytes(TMC_PORT, tx, sizeof tx);
    uart_wait_tx_done(TMC_PORT, pdMS_TO_TICKS(20));
    const int n = uart_read_bytes(TMC_PORT, rx, sizeof rx, pdMS_TO_TICKS(15));
    g_uart_transactions = g_uart_transactions + 1U;
    const bool ok = n == 12 && std::memcmp(rx, tx, sizeof tx) == 0 && rx[4] == 0x05 && rx[5] == 0xFF &&
                    rx[6] == reg && tmcCrc(rx + 4, 7) == rx[11];
    if (!ok) {
        g_uart_errors = g_uart_errors + 1U;
        return false;
    }
    value = (static_cast<uint32_t>(rx[7]) << 24) | (static_cast<uint32_t>(rx[8]) << 16) |
            (static_cast<uint32_t>(rx[9]) << 8) | rx[10];
    return true;
}

// Writes one register; true when the echo of the datagram came back unchanged.
bool tmcWrite(uint8_t addr, uint8_t reg, uint32_t value)
{
    uint8_t tx[8] = {0x05, addr, static_cast<uint8_t>(reg | 0x80U), static_cast<uint8_t>(value >> 24),
                     static_cast<uint8_t>(value >> 16), static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value),
                     0};
    tx[7] = tmcCrc(tx, 7);
    uint8_t rx[8];
    uart_flush_input(TMC_PORT);
    uart_write_bytes(TMC_PORT, tx, sizeof tx);
    uart_wait_tx_done(TMC_PORT, pdMS_TO_TICKS(20));
    const int n = uart_read_bytes(TMC_PORT, rx, sizeof rx, pdMS_TO_TICKS(10));
    g_uart_transactions = g_uart_transactions + 1U;
    const bool ok = n == 8 && std::memcmp(rx, tx, sizeof tx) == 0;
    if (!ok) {
        g_uart_errors = g_uart_errors + 1U;
    }
    return ok;
}

// True when every driver answered and, in experiment 7B, the current was written and counted by
// the driver. The caller never lowers DRIVER_ENABLE when this is false.
bool g_tmc_ready = false;

bool tmcInit()
{
    uart_config_t config{};
    config.baud_rate = 500000;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_driver_install(TMC_PORT, 512, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(TMC_PORT, &config));
    ESP_ERROR_CHECK(uart_set_pin(TMC_PORT, TMC_TX, TMC_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    vTaskDelay(pdMS_TO_TICKS(50));
    bool ready = true;
    for (int a = 0; a < TMC_DRIVERS; ++a) {
        uint32_t ioin = 0;
        uint32_t chop = 0;
        bool ok_io = false;
        bool ok_chop = false;
        int attempts = 0;
        // After a reset in the middle of a datagram the first ones can be ignored (7A): retry.
        while (attempts < 20 && !(ok_io && ok_chop)) {
            ++attempts;
            ok_io = tmcRead(static_cast<uint8_t>(a), REG_IOIN, ioin) && (ioin >> 24) == 0x21U;
            ok_chop = ok_io && tmcRead(static_cast<uint8_t>(a), REG_CHOPCONF, chop);
            if (!(ok_io && ok_chop)) {
                vTaskDelay(pdMS_TO_TICKS(100));
            }
        }
        const uint32_t mres = (chop >> 24) & 0xFU;
        g_microsteps[a] = mres <= 8U ? 256U >> mres : 0U;
        ready = ready && ok_io && ok_chop;
        std::printf("TMC addr %d: IOIN %s 0x%08" PRIX32 " (ENN bit %" PRIu32 "), CHOPCONF %s 0x%08" PRIX32
                    ", %" PRIu32 " microsteps per step, %d attempt(s)\n",
                    a, ok_io ? "ok" : "FAILED", ioin, ioin & 1U, ok_chop ? "ok" : "FAILED", chop, g_microsteps[a],
                    attempts);
    }
#if PLAN == 8
    // 7B: the motor of X is going to be energised (the enable line is shared, Y and Z have no
    // motor). Before the enable goes low the current is set low over the UART and the PDN_UART
    // function of the pin is disabled, so that the UART stays in use, and i_scale_analog is turned
    // off so that the current comes from the internal reference and IRUN alone, not from VREF, and
    // en_spreadcycle (GCONF bit 2) is set: spreadCycle instead of stealthChop at every speed. IHOLD_IRUN cannot be read back, so each write
    // is accepted only if the echo is right and IFCNT rose by two (two writes).
    for (int a = 0; a < TMC_DRIVERS && ready; ++a) {
        uint32_t gconf = 0;
        uint32_t if0 = 0;
        uint32_t if1 = 0;
        const bool r = tmcRead(static_cast<uint8_t>(a), REG_GCONF, gconf) &&
                       tmcRead(static_cast<uint8_t>(a), REG_IFCNT, if0);
        const bool w1 = r && tmcWrite(static_cast<uint8_t>(a), REG_GCONF, (gconf | (1U << 6U) | (1U << 2U)) & ~1U);
        const bool w2 = w1 && tmcWrite(static_cast<uint8_t>(a), REG_IHOLD_IRUN,
                                       (4U << 16U) | (TMC_IRUN << 8U) | TMC_IHOLD);
        const bool counted = w2 && tmcRead(static_cast<uint8_t>(a), REG_IFCNT, if1) && ((if1 - if0) & 0xFFU) == 2U;
        ready = ready && counted;
        std::printf("TMC addr %d: GCONF 0x%08" PRIX32 ", pdn_disable and IHOLD %u IRUN %u of 31 written %s (IFCNT %" PRIu32
                    " -> %" PRIu32 ")\n",
                    a, gconf, static_cast<unsigned>(TMC_IHOLD), static_cast<unsigned>(TMC_IRUN),
                    counted ? "and counted by the driver" : "NOT VERIFIED", if0, if1);
    }
#endif
    g_tmc_ready = ready;
    std::printf("TMC ready: %s\n", ready ? "yes" : "NO, the driver enable stays high and no phase runs");
    return ready;
}

// Before a phase: the enable line as the phase wants it, then MSCNT of every driver.
void tmcBefore(const Phase& ph)
{
    gpio_set_level(DRIVER_ENABLE, (ph.drivers_on && g_tmc_ready) ? 0 : 1);
    g_sg_n = 0;
    g_sg_low = 0;
    g_sg_sum = 0;
    g_sg_min = 0xFFFFFFFFU;
    g_sg_max = 0;
    g_tstep_min = 0xFFFFFFFFU;
    vTaskDelay(pdMS_TO_TICKS(50));
    g_before_ok = true;
    for (int a = 0; a < TMC_DRIVERS; ++a) {
        g_before_ok = tmcRead(static_cast<uint8_t>(a), REG_MSCNT, g_mscnt_before[a]) && g_before_ok;
    }
}

// After a phase, with `counts` the PCNT of each axis: MSCNT again and the comparison. Which
// address belongs to which axis is not known, so every address is compared with every axis.
void tmcAfter(const Phase& ph, const int counts[AXES])
{
    vTaskDelay(pdMS_TO_TICKS(100));  // the traffic task, if any, has stopped
    const char* axis_name = "XYZ";
    for (int a = 0; a < TMC_DRIVERS; ++a) {
        uint32_t after = 0;
        const bool ok = tmcRead(static_cast<uint8_t>(a), REG_MSCNT, after) && g_before_ok;
        const uint32_t delta = (after - g_mscnt_before[a]) & 0x3FFU;
        std::printf("  TMC addr %d: MSCNT %4" PRIu32 " -> %4" PRIu32 " delta %4" PRIu32 " (%s, N=%" PRIu32 ")", a,
                    g_mscnt_before[a], after, delta, ok ? "read ok" : "READ FAILED", g_microsteps[a]);
        bool matched = false;
        for (int x = 0; x < AXES; ++x) {
            const uint32_t per = g_microsteps[a] != 0 ? 256U / g_microsteps[a] : 0U;
            const uint32_t plus = (static_cast<uint32_t>(counts[x]) * per) & 0x3FFU;
            const uint32_t minus = (0U - plus) & 0x3FFU;
            if (counts[x] != 0 && delta == plus) {
                std::printf(" = +%c steps", axis_name[x]);
                matched = true;
            } else if (counts[x] != 0 && delta == minus) {
                std::printf(" = -%c steps", axis_name[x]);
                matched = true;
            }
        }
        if (!matched) {
            std::printf(delta == 0 ? " = no change" : " = NOT a count of any axis");
        }
        std::printf("\n");
    }
    uint32_t drv = 0;
    const bool ok_drv = tmcRead(0, REG_DRV_STATUS, drv);
    std::printf("  X driver DRV_STATUS %s 0x%08" PRIX32 ": over-temp warning %" PRIu32 ", over-temp %" PRIu32
                ", short to ground %" PRIu32 " %" PRIu32 ", short to supply %" PRIu32 " %" PRIu32
                ", open load %" PRIu32 " %" PRIu32 ", cs_actual %" PRIu32 ", stealthChop %" PRIu32 "\n",
                ok_drv ? "ok" : "READ FAILED", drv, drv & 1U, (drv >> 1U) & 1U, (drv >> 2U) & 1U, (drv >> 3U) & 1U,
                (drv >> 4U) & 1U, (drv >> 5U) & 1U, (drv >> 6U) & 1U, (drv >> 7U) & 1U, (drv >> 16U) & 0x1FU,
                (drv >> 30U) & 1U);
    if (g_sg_n != 0) {
        std::printf("  X StallGuard SG_RESULT over %" PRIu32 " samples: min %" PRIu32 ", mean %" PRIu32 ", max %" PRIu32
                    "; TSTEP min %" PRIu32 "; below 32 in %" PRIu32 " samples\n",
                    g_sg_n, g_sg_min, g_sg_sum / g_sg_n, g_sg_max, g_tstep_min, g_sg_low);
    }
    (void)ph;
    if (ph.release || !ph.drivers_on) {
        gpio_set_level(DRIVER_ENABLE, 1);
    }
}

// Traffic on the wire while the steps run (LOAD_UART): reads of IOIN and IFCNT of every driver.
void tmcTrafficTask(void*)
{
    for (;;) {
        if ((g_loads & LOAD_SG) != 0) {
            // 7B: StallGuard result and step time of X while the motor runs.
            uint32_t sg = 0;
            uint32_t ts = 0;
            if (tmcRead(0, REG_SG_RESULT, sg) && tmcRead(0, REG_TSTEP, ts)) {
                g_sg_n = g_sg_n + 1U;
                g_sg_low = g_sg_low + (sg < 32U ? 1U : 0U);
                g_sg_sum = g_sg_sum + sg;
                g_sg_min = sg < g_sg_min ? sg : g_sg_min;
                g_sg_max = sg > g_sg_max ? sg : g_sg_max;
                g_tstep_min = ts < g_tstep_min ? ts : g_tstep_min;
            }
            vTaskDelay(1);
            continue;
        }
        if ((g_loads & LOAD_UART) == 0) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        for (int a = 0; a < TMC_DRIVERS && (g_loads & LOAD_UART) != 0; ++a) {
            uint32_t v = 0;
            (void)tmcRead(static_cast<uint8_t>(a), REG_IOIN, v);
            (void)tmcRead(static_cast<uint8_t>(a), REG_IFCNT, v);
        }
        vTaskDelay(1);
    }
}

#endif  // EXP7 || EXP8

#if EXP8

// ---- Experiment 8 (#22): every main-board subsystem together with the step stream ----------
//
// Core 1 carries the fill (GDMA interrupt, integer maths). On core 0: WiFi, the HTTP server and
// a WebSocket pushing a status message, a TCP sink for an upload, the SD card read at a print's
// byte rate through a G-code parser into a stand-in planner (float maths) and a block queue drained
// at the line rate, the CAN chain, the TMC UART polled for the three drivers, and the NeoPixel.
// Idle tasks of both cores are watched by the task watchdog (panic on a trigger).

constexpr gpio_num_t NEO_PIN = GPIO_NUM_48;
constexpr gpio_num_t SD_SCK = GPIO_NUM_39;
constexpr gpio_num_t SD_MISO = GPIO_NUM_40;
constexpr gpio_num_t SD_MOSI = GPIO_NUM_41;
constexpr gpio_num_t SD_CS = GPIO_NUM_42;
constexpr uint32_t PRINT_BYTES_PER_S = 300000;
constexpr std::size_t SD_BLOCK = 4096;

volatile int g_ws_fd = -1;
volatile uint32_t g_ws_frames = 0;
volatile uint32_t g_ws_errors = 0;
volatile uint64_t g_sd_bytes = 0;
volatile uint32_t g_sd_stalls_max_ms = 0;  // longest read, ms
volatile uint32_t g_parse_lines = 0;
volatile uint32_t g_planned = 0;
volatile uint32_t g_underruns = 0;
volatile uint32_t g_seg_full = 0;
volatile uint32_t g_neo_updates = 0;
volatile uint32_t g_tmc_polls = 0;
volatile uint32_t g_tmc_poll_errors = 0;
volatile uint32_t g_boot_count = 0;

esp_err_t wsHandler(httpd_req_t* req)
{
    if (req->method == HTTP_GET) {
    }
    return ESP_OK;
}

void wsTask(void*)
{
    char text[256];
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (g_httpd == nullptr) {
            continue;
        }
        // The WebSocket clients are the open sockets the server marks as such (the handler is not
        // called for the handshake in this IDF version: the first attempt saved the socket there
        // and never sent a frame).
        std::size_t clients = 8;
        int fds[8];
        if (httpd_get_client_list(g_httpd, &clients, fds) != ESP_OK) {
            continue;
        }
        const int n = std::snprintf(text, sizeof text,
                                    "{\"state\":\"printing\",\"x\":%u,\"y\":%u,\"z\":%u,\"e\":%u,\"hotend\":210.1,\"bed\":60.0,"
                                    "\"speed\":%u,\"frames\":%u,\"planned\":%u,\"underruns\":%u,\"heap\":%u}",
                                    static_cast<unsigned>(g_consumed % 1000), static_cast<unsigned>(g_consumed % 997),
                                    static_cast<unsigned>(g_consumed % 3), static_cast<unsigned>(g_planned % 10000),
                                    40000U, static_cast<unsigned>(g_ws_frames), static_cast<unsigned>(g_planned),
                                    static_cast<unsigned>(g_underruns),
                                    static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)));
        for (std::size_t i = 0; i < clients; ++i) {
            if (httpd_ws_get_fd_info(g_httpd, fds[i]) != HTTPD_WS_CLIENT_WEBSOCKET) {
                continue;
            }
            httpd_ws_frame_t frame{};
            frame.type = HTTPD_WS_TYPE_TEXT;
            frame.payload = reinterpret_cast<uint8_t*>(text);
            frame.len = static_cast<std::size_t>(n);
            if (httpd_ws_send_frame_async(g_httpd, fds[i], &frame) == ESP_OK) {
                g_ws_frames = g_ws_frames + 1U;
            } else {
                g_ws_errors = g_ws_errors + 1U;
            }
        }
    }
}

// ---- G-code parser (as in spikes/sd-print), float maths only -------------------------------

struct Seg
{
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
    float e = 0.0F;
    float f = 0.0F;
};

const float POW10[] = {1.0F, 10.0F, 100.0F, 1000.0F, 10000.0F, 100000.0F, 1000000.0F};

inline const char* parseNumber(const char* p, float& out)
{
    bool neg = false;
    if (*p == '-') {
        neg = true;
        ++p;
    } else if (*p == '+') {
        ++p;
    }
    uint32_t mantissa = 0;
    uint32_t decimals = 0;
    bool frac = false;
    for (;; ++p) {
        const char c = *p;
        if (c >= '0' && c <= '9') {
            if (mantissa < 100000000U) {
                mantissa = mantissa * 10U + static_cast<uint32_t>(c - '0');
                decimals += frac ? 1U : 0U;
            }
        } else if (c == '.' && !frac) {
            frac = true;
        } else {
            break;
        }
    }
    if (decimals > 6U) {
        decimals = 6U;
    }
    const float v = static_cast<float>(mantissa) / POW10[decimals];
    out = neg ? -v : v;
    return p;
}

bool parseLine(const char* p, const char* end, Seg& seg)
{
    while (p < end && (*p == ' ' || *p == '\t')) {
        ++p;
    }
    if (p >= end || (*p != 'G' && *p != 'g')) {
        return false;
    }
    ++p;
    if (p >= end || (*p != '0' && *p != '1') || (p + 1 < end && p[1] >= '0' && p[1] <= '9')) {
        return false;
    }
    ++p;
    bool any = false;
    while (p < end && *p != ';') {
        const char c = *p++;
        float v = 0.0F;
        switch (c) {
            case 'X': case 'x': p = parseNumber(p, v); seg.x = v; any = true; break;
            case 'Y': case 'y': p = parseNumber(p, v); seg.y = v; any = true; break;
            case 'Z': case 'z': p = parseNumber(p, v); seg.z = v; any = true; break;
            case 'E': case 'e': p = parseNumber(p, v); seg.e = v; any = true; break;
            case 'F': case 'f': p = parseNumber(p, v); seg.f = v; any = true; break;
            default: break;
        }
    }
    return any;
}

// Single-producer single-consumer rings between the SD task, the planner stand-in and the consumer.
constexpr std::size_t Q_DEPTH = 256;
struct Block
{
    float v_in = 0.0F;
    float v_out = 0.0F;
    float len = 0.0F;
    float t_acc = 0.0F;
    float t_cru = 0.0F;
    float t_dec = 0.0F;
    float ux = 0.0F;
    float uy = 0.0F;
    float uz = 0.0F;
    float ue = 0.0F;
    float feed = 0.0F;
    float spare = 0.0F;
};
Seg g_seg_q[Q_DEPTH];
volatile uint32_t g_seg_head = 0;  // written by the producer
volatile uint32_t g_seg_tail = 0;  // written by the consumer
Block g_blk_q[Q_DEPTH];
volatile uint32_t g_blk_head = 0;
volatile uint32_t g_blk_tail = 0;

bool mountSd(sdmmc_card_t** card)
{
    spi_bus_config_t bus{};
    bus.mosi_io_num = SD_MOSI;
    bus.miso_io_num = SD_MISO;
    bus.sclk_io_num = SD_SCK;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = 4096;
    const esp_err_t bus_err = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);
    if (bus_err != ESP_OK) {
        std::printf("EXP8: spi_bus_initialize failed: %s\n", esp_err_to_name(bus_err));
        return false;
    }
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SPI2_HOST;
    host.max_freq_khz = 20000;
    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = SD_CS;
    slot.host_id = SPI2_HOST;
    esp_vfs_fat_mount_config_t mount{};
    mount.format_if_mount_failed = false;
    mount.max_files = 4;
    mount.allocation_unit_size = 16 * 1024;
    const esp_err_t mount_err = esp_vfs_fat_sdspi_mount("/sd", &host, &slot, &mount, card);
    if (mount_err != ESP_OK) {
        std::printf("EXP8: esp_vfs_fat_sdspi_mount failed: %s (0x%x)\n", esp_err_to_name(mount_err),
                    static_cast<unsigned>(mount_err));
    }
    return mount_err == ESP_OK;
}

// G-code text from the SD task (core 0, with the driver) to the parser task (core 1, computation
// only). The storage is in PSRAM, as a read-ahead of the product would be.
constexpr std::size_t GCODE_SB_BYTES = 32 * 1024;
StreamBufferHandle_t g_gcode_sb = nullptr;

bool gcodeBufferInit()
{
    static StaticStreamBuffer_t control;
    auto* storage = static_cast<uint8_t*>(heap_caps_malloc(GCODE_SB_BYTES + 1, MALLOC_CAP_SPIRAM));
    if (storage == nullptr) {
        return false;
    }
    g_gcode_sb = xStreamBufferCreateStatic(GCODE_SB_BYTES, 1, storage, &control);
    return g_gcode_sb != nullptr;
}

// Reads the G-code file at a print's byte rate and hands the text to the parser task.
void sdTask(void*)
{
    static char block[SD_BLOCK];
    FILE* f = std::fopen("/sd/test.gco", "rb");
    if (f == nullptr) {
        std::printf("EXP8 sdTask: /sd/test.gco not found\n");
        vTaskDelete(nullptr);
    }
    const int64_t period_us = static_cast<int64_t>(SD_BLOCK) * 1000000 / PRINT_BYTES_PER_S;
    int64_t next = esp_timer_get_time();
    for (;;) {
        const int64_t t = esp_timer_get_time();
        const std::size_t n = std::fread(block, 1, SD_BLOCK, f);
        const uint32_t ms = static_cast<uint32_t>((esp_timer_get_time() - t) / 1000);
        if (ms > g_sd_stalls_max_ms) {
            g_sd_stalls_max_ms = ms;
        }
        g_sd_bytes = g_sd_bytes + n;
        if (n < SD_BLOCK) {
            std::rewind(f);
        }
        xStreamBufferSend(g_gcode_sb, block, n, portMAX_DELAY);
        next += period_us;
        const int64_t wait = next - esp_timer_get_time();
        if (wait > 1000) {
            vTaskDelay(pdMS_TO_TICKS(static_cast<uint32_t>(wait / 1000)));
        } else if (wait < -200000) {
            next = esp_timer_get_time();
        }
    }
}

// Parses the text into the segment ring.
void parserTask(void*)
{
    static char block[SD_BLOCK + 128];
    std::size_t carry = 0;
    for (;;) {
        const std::size_t n = xStreamBufferReceive(g_gcode_sb, block + carry, SD_BLOCK, portMAX_DELAY);
        const std::size_t total = carry + n;
        std::size_t pos = 0;
        while (pos < total) {
            const char* nl = static_cast<const char*>(std::memchr(block + pos, '\n', total - pos));
            if (nl == nullptr) {
                break;
            }
            Seg seg;
            if (parseLine(block + pos, nl, seg)) {
                g_parse_lines = g_parse_lines + 1U;
                while (g_seg_head - g_seg_tail >= Q_DEPTH) {
                    g_seg_full = g_seg_full + 1U;
                    vTaskDelay(1);
                }
                g_seg_q[g_seg_head % Q_DEPTH] = seg;
                __sync_synchronize();
                g_seg_head = g_seg_head + 1U;
            }
            pos = static_cast<std::size_t>(nl - block) + 1;
        }
        carry = total - pos;
        std::memmove(block, block + pos, carry);
    }
}

// Stand-in planner: a junction speed from the angle to the previous segment and a trapezoid for
// the block, in float, as the real planner would (square roots, divides, a dot product).
void plannerTask(void*)
{
    Seg prev;
    float pux = 1.0F;
    float puy = 0.0F;
    float puz = 0.0F;
    for (;;) {
        if (g_seg_tail == g_seg_head) {
            vTaskDelay(1);
            continue;
        }
        const Seg s = g_seg_q[g_seg_tail % Q_DEPTH];
        __sync_synchronize();
        g_seg_tail = g_seg_tail + 1U;
        const float dx = s.x - prev.x;
        const float dy = s.y - prev.y;
        const float dz = s.z - prev.z;
        const float len = sqrtf(dx * dx + dy * dy + dz * dz) + 1.0e-6F;
        const float ux = dx / len;
        const float uy = dy / len;
        const float uz = dz / len;
        const float cos_t = ux * pux + uy * puy + uz * puz;
        const float sin_half = sqrtf(0.5F * (1.0F - cos_t));
        const float r = 0.05F * sin_half / (1.0F - sin_half + 1.0e-6F);
        const float v_junction = sqrtf(5000.0F * r);
        const float v_nom = (s.f > 1.0F ? s.f : 6000.0F) / 60.0F;
        const float v_in = v_junction < v_nom ? v_junction : v_nom;
        const float v_pk = sqrtf(0.5F * (v_in * v_in + v_nom * v_nom));
        Block b;
        b.v_in = v_in;
        b.v_out = v_in;
        b.len = len;
        b.t_acc = (v_pk - v_in) / 5000.0F;
        b.t_dec = b.t_acc;
        b.t_cru = len / v_pk;
        b.ux = ux;
        b.uy = uy;
        b.uz = uz;
        b.ue = s.e / len;
        b.feed = v_nom;
        while (g_blk_head - g_blk_tail >= Q_DEPTH) {
            vTaskDelay(1);
        }
        g_blk_q[g_blk_head % Q_DEPTH] = b;
        __sync_synchronize();
        g_blk_head = g_blk_head + 1U;
        g_planned = g_planned + 1U;
        prev = s;
        pux = ux;
        puy = uy;
        puz = uz;
    }
}

// Drains the block queue at the line rate (10,000 per second): the generator's share of the work.
void blockConsumerTask(void*)
{
    for (;;) {
        vTaskDelay(1);  // 1 ms: ten blocks per tick at 10,000 lines/s
        for (int i = 0; i < 10; ++i) {
            if (g_blk_tail == g_blk_head) {
                g_underruns = g_underruns + 1U;
                break;
            }
            g_blk_tail = g_blk_tail + 1U;
        }
    }
}

// ---- NeoPixel on RMT -------------------------------------------------------------------------

rmt_channel_handle_t g_neo_chan = nullptr;
rmt_encoder_handle_t g_neo_enc = nullptr;

bool neoInit()
{
    rmt_tx_channel_config_t cfg{};
    cfg.gpio_num = NEO_PIN;
    cfg.clk_src = RMT_CLK_SRC_DEFAULT;
    cfg.resolution_hz = 10000000;
    cfg.mem_block_symbols = 48;
    cfg.trans_queue_depth = 2;
    if (rmt_new_tx_channel(&cfg, &g_neo_chan) != ESP_OK) {
        return false;
    }
    rmt_bytes_encoder_config_t enc{};
    enc.bit0.level0 = 1;
    enc.bit0.duration0 = 3;  // 0.3 us high
    enc.bit0.level1 = 0;
    enc.bit0.duration1 = 9;  // 0.9 us low
    enc.bit1.level0 = 1;
    enc.bit1.duration0 = 9;
    enc.bit1.level1 = 0;
    enc.bit1.duration1 = 3;
    enc.flags.msb_first = 1;
    if (rmt_new_bytes_encoder(&enc, &g_neo_enc) != ESP_OK) {
        return false;
    }
    return rmt_enable(g_neo_chan) == ESP_OK;
}

void neoTask(void*)
{
    uint8_t color[3] = {0, 8, 0};
    rmt_transmit_config_t tx{};
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(500));
        color[0] = static_cast<uint8_t>(color[0] + 5U);
        if (rmt_transmit(g_neo_chan, g_neo_enc, color, sizeof color, &tx) == ESP_OK) {
            (void)rmt_tx_wait_all_done(g_neo_chan, 50);
            g_neo_updates = g_neo_updates + 1U;
        }
    }
}

// ---- TMC UART polling (the drivers are disabled) ---------------------------------------------

void tmcPollTask(void*)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(10));
        for (int a = 0; a < TMC_DRIVERS; ++a) {
            uint32_t v = 0;
            const bool ok1 = tmcRead(static_cast<uint8_t>(a), REG_DRV_STATUS, v);
            const bool ok2 = tmcRead(static_cast<uint8_t>(a), REG_MSCNT, v);
            g_tmc_polls = g_tmc_polls + 2U;
            g_tmc_poll_errors = g_tmc_poll_errors + (ok1 ? 0U : 1U) + (ok2 ? 0U : 1U);
        }
    }
}

// ---- Statistics -------------------------------------------------------------------------------

struct TaskSnap
{
    char name[16];
    uint32_t time;
    int core;
};

struct Snap
{
    uint32_t total = 0;
    uint32_t idle0 = 0;
    uint32_t idle1 = 0;
    int count = 0;
    TaskSnap task[28];
};

void takeSnap(Snap& snap)
{
    static TaskStatus_t status[40];
    uint32_t total = 0;
    const UBaseType_t n = uxTaskGetSystemState(status, 40, &total);
    snap.total = total;
    snap.count = 0;
    for (UBaseType_t i = 0; i < n; ++i) {
        if (std::strcmp(status[i].pcTaskName, "IDLE0") == 0) {
            snap.idle0 = status[i].ulRunTimeCounter;
        } else if (std::strcmp(status[i].pcTaskName, "IDLE1") == 0) {
            snap.idle1 = status[i].ulRunTimeCounter;
        }
        if (snap.count < 28) {
            TaskSnap& t = snap.task[snap.count++];
            std::strncpy(t.name, status[i].pcTaskName, sizeof t.name - 1);
            t.name[sizeof t.name - 1] = '\0';
            t.time = status[i].ulRunTimeCounter;
            t.core = static_cast<int>(status[i].xCoreID);
        }
    }
}

void printInventory()
{
    std::printf("== interrupts allocated (esp_intr_dump) ==\n");
    esp_intr_dump(stdout);
    // GDMA AHB channels still free: allocate until the driver refuses, then give them back.
    gdma_channel_handle_t spare[8] = {};
    int free_ahb = 0;
    for (; free_ahb < 8; ++free_ahb) {
        gdma_channel_alloc_config_t a{};
        if (gdma_new_ahb_channel(&a, &spare[free_ahb], nullptr) != ESP_OK) {
            break;
        }
    }
    for (int i = 0; i < free_ahb; ++i) {
        gdma_del_channel(spare[i]);
    }
    std::printf("DMA: %d AHB GDMA channels of 5 still free after every subsystem is up\n", free_ahb);
}

Snap g_snap_a;
Snap g_snap_b;

void statsTask(void*)
{
    Snap* before = &g_snap_a;
    Snap* after = &g_snap_b;
    takeSnap(*before);
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(60000));
        takeSnap(*after);
        const uint32_t dt = after->total - before->total;
        const double idle0 = dt != 0 ? 100.0 * static_cast<double>(after->idle0 - before->idle0) / dt : 0.0;
        const double idle1 = dt != 0 ? 100.0 * static_cast<double>(after->idle1 - before->idle1) / dt : 0.0;
        std::printf("STATS [%lld s] idle core 0 %.1f %%, core 1 %.1f %% | heap internal free %u, lowest %u, largest %u\n",
                    static_cast<long long>(esp_timer_get_time() / 1000000), idle0, idle1,
                    static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                    static_cast<unsigned>(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                    static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
        std::printf("STATS load: http %u, ws frames %u (errors %u), tcp %u B, sd %llu B (longest read %u ms), parsed %u, "
                    "planned %u, underruns %u (seg ring full %u), tmc polls %u (errors %u), can %u frames (%u failed), "
                    "neo %u, step EOF %u err %u late %u floor %u\n",
                    static_cast<unsigned>(g_http_requests), static_cast<unsigned>(g_ws_frames),
                    static_cast<unsigned>(g_ws_errors), static_cast<unsigned>(g_tcp_bytes),
                    static_cast<unsigned long long>(g_sd_bytes), static_cast<unsigned>(g_sd_stalls_max_ms),
                    static_cast<unsigned>(g_parse_lines), static_cast<unsigned>(g_planned),
                    static_cast<unsigned>(g_underruns), static_cast<unsigned>(g_seg_full),
                    static_cast<unsigned>(g_tmc_polls), static_cast<unsigned>(g_tmc_poll_errors),
                    static_cast<unsigned>(g_can_frames), static_cast<unsigned>(g_can_failures),
                    static_cast<unsigned>(g_neo_updates), static_cast<unsigned>(g_consumed),
                    static_cast<unsigned>(g_errors), static_cast<unsigned>(g_late), static_cast<unsigned>(g_min_owned));
        // The busiest tasks of the interval, each listed once.
        bool used[28] = {};
        for (int round = 0; round < 7 && dt != 0; ++round) {
            int best = -1;
            uint32_t best_delta = 0;
            for (int i = 0; i < after->count; ++i) {
                if (used[i] || std::strncmp(after->task[i].name, "IDLE", 4) == 0) {
                    continue;
                }
                for (int j = 0; j < before->count; ++j) {
                    if (std::strcmp(after->task[i].name, before->task[j].name) == 0) {
                        const uint32_t d = after->task[i].time - before->task[j].time;
                        if (d > best_delta) {
                            best_delta = d;
                            best = i;
                        }
                    }
                }
            }
            if (best < 0) {
                break;
            }
            used[best] = true;
            std::printf("STATS   task %-10s core %d  %.2f %% of one core\n", after->task[best].name, after->task[best].core,
                        100.0 * static_cast<double>(best_delta) / dt);
        }
        std::fflush(stdout);
        Snap* swap = before;
        before = after;
        after = swap;
    }
}

#endif  // EXP8

// ---- One phase ----------------------------------------------------------------------------

void printLoads()
{
    std::printf("  load counters: udp %" PRIu32 " B, tcp %" PRIu32 " B, http %" PRIu32
                ", can %" PRIu32 " frames (%" PRIu32 " failed, %" PRIu32 " bus-off), psram %" PRIu32 " rounds, nvs %" PRIu32 " commits\n",
                g_udp_bytes, g_tcp_bytes, g_http_requests, g_can_frames, g_can_failures, g_can_busoff, g_psram_mb,
                g_nvs_commits);
}

void runPhase(int index, const Phase& ph)
{
#if EXP7
    tmcBefore(ph);
#endif
#if EXP8
    g_loads = static_cast<uint8_t>(ph.loads & ~(g_opt_can != 0 ? 0U : LOAD_CAN));
#else
    g_loads = ph.loads;
#endif
    vTaskDelay(pdMS_TO_TICKS(1000));  // let the loads reach steady state

    configureLcd();
    setupAxes(ph);
    linkRing();
    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_clear_count(g_pcnt[a]);
    }
    g_consumed = 0;
    g_errors = 0;
    g_late = 0;
    g_window = ph.window;
    g_min_owned = RING_BUFS;
    g_dt_max = 0;
    g_dt_min = UINT32_MAX;
    g_isr_max = 0;
    g_isr_cycles = 0;
    g_isr_cycles_at_end = 0;
    g_wake_max = 0;
    g_t_first_us = 0;
    g_t_end_us = 0;
    g_active_eofs = static_cast<uint32_t>(g_end_tick / BUF_BYTES);
    g_last_entry = 0;
    g_next_abs = 0;
#if EXP8
    // Only the alarms that fall while the stream runs count.
    g_estop_n = 0;
    g_estop_max = 0;
    g_estop_max_beat = 0;
    g_estop_sum = 0;
    for (volatile uint32_t& h : g_estop_hist) {
        h = 0;
    }
#endif
    refill();  // prime the whole ring; the interrupt is not running yet

#if PLAN == 11
    armHangOutputs();
#endif
    gpio_set_level(MARKER, 1);
    gdma_reset(g_dma);
    ESP_ERROR_CHECK(gdma_start(g_dma, reinterpret_cast<intptr_t>(&g_desc[0])));
    const int64_t t0 = esp_timer_get_time();
    lcd_ll_start(&LCD_CAM);
#if PLAN == 11
    startHang();
#endif

    const uint64_t stop_after = (g_end_tick + STEP_CLOCK_HZ / 50) / BUF_BYTES + 2;
    const int64_t deadline = t0 + (static_cast<int64_t>(g_end_tick) * 1000000 / STEP_CLOCK_HZ) +
                             10000000;
    int64_t next_beat = t0 + 10000000;
    bool aborted = false;
    while (g_consumed < stop_after && g_errors == 0 && esp_timer_get_time() < deadline) {
#if EXP7
        vTaskDelay(pdMS_TO_TICKS(ph.stop_at_ms != 0 ? 2 : 100));
        if (ph.stop_at_ms != 0 && esp_timer_get_time() - t0 >= static_cast<int64_t>(ph.stop_at_ms) * 1000) {
            aborted = true;
            break;
        }
#else
        vTaskDelay(pdMS_TO_TICKS(100));
#endif
        if (esp_timer_get_time() >= next_beat) {
            next_beat += 10000000;
            std::printf("  [%5.0f s] EOF %" PRIu32 " err %" PRIu32 " late %" PRIu32
                        " min_owned %" PRIu32 " isr_max %" PRIu32 " us gap_max %" PRIu32 " us | udp %" PRIu32
                        " tcp %" PRIu32 " http %" PRIu32 " psram %" PRIu32 " nvs %" PRIu32 "\n",
                        static_cast<double>(esp_timer_get_time() - t0) / 1e6, g_consumed, g_errors,
                        g_late, g_min_owned, g_isr_max / CPU_MHZ, g_dt_max_beat / CPU_MHZ, g_udp_bytes,
                        g_tcp_bytes, g_http_requests, g_psram_mb, g_nvs_commits);
            g_dt_max_beat = 0;
#if EXP8
            printEstop();
#endif
            std::fflush(stdout);
        }
    }
    const int64_t t1 = esp_timer_get_time();
#if EXP8
    printEstop();
#endif
    lcd_ll_stop(&LCD_CAM);
    gdma_stop(g_dma);
    gpio_set_level(MARKER, 0);
#if PLAN == 11
    disarmHangOutputs();
#endif
    const uint32_t loads_seen = g_loads;
    g_loads = 0;

    int counts[AXES] = {};
    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_get_count(g_pcnt[a], &counts[a]);
    }
    const double buf_us = static_cast<double>(BUF_BYTES) * 1.0e6 / STEP_CLOCK_HZ;
    const double elapsed_us = static_cast<double>(t1 - t0);
    std::printf("PHASE %d: %s (loads %" PRIu32 ")\n", index, ph.name, loads_seen);
    std::printf("  ran %.2f s; EOF %" PRIu32 ", descr_err %" PRIu32 ", late pulses %" PRIu32 "\n",
                elapsed_us / 1e6, g_consumed, g_errors, g_late);
    std::printf("  lookahead floor: %" PRIu32 " of %u buffers owned by the DMA at an interrupt"
                " = %.1f ms of %.1f ms\n",
                g_min_owned, static_cast<unsigned>(g_window), g_min_owned * buf_us / 1000.0,
                g_window * buf_us / 1000.0);
    std::printf("  interrupt-to-interrupt: min %.1f us, max %.1f us (nominal %.1f us)\n",
                static_cast<double>(g_dt_min) / CPU_MHZ, static_cast<double>(g_dt_max) / CPU_MHZ,
                buf_us);
    // The load is taken up to the last step: the idle tail after it is cheap to fill and
    // would dilute the figure (the polling task can also be late under load).
    const double active_us = static_cast<double>(g_t_end_us - g_t_first_us);
    std::printf("  fill interrupt: max %.1f us, mean %.1f us, core 1 load %.1f %% while stepping\n",
                static_cast<double>(g_isr_max) / CPU_MHZ,
                g_active_eofs ? static_cast<double>(g_isr_cycles_at_end) / CPU_MHZ / g_active_eofs
                              : 0.0,
                active_us > 0
                    ? static_cast<double>(g_isr_cycles_at_end) / CPU_MHZ * 100.0 / active_us
                    : 0.0);
#if FILL_TASK
    std::printf("  fill in a task: longest wait from the interrupt to the refill %.1f us\n",
                static_cast<double>(g_wake_max) / CPU_MHZ);
#endif
    const char* name = "XYZ";
    bool all_ok = true;
    for (int a = 0; a < AXES; ++a) {
        const bool ok = aborted || static_cast<uint32_t>(counts[a]) == g_axis[a].n_total;
        all_ok = all_ok && ok;
        std::printf("  %c: v %6" PRIu32 " expected %10" PRIu32 " PCNT %10d  %s\n", name[a],
                    g_axis[a].v, g_axis[a].n_total, counts[a], ok ? "ok" : "MISMATCH");
    }
#if EXP7
    tmcAfter(ph, counts);
    std::printf("  UART transactions %" PRIu32 ", errors %" PRIu32 " (counted since boot)\n", g_uart_transactions,
                g_uart_errors);
#endif
    printLoads();
    printHeap("the end of the phase");
    std::printf("  RESULT %s\n", (all_ok && g_errors == 0 && g_late == 0) ? "PASS" : "FAIL");
    std::fflush(stdout);
#if EXP7
    if (ph.pause_after_ms != 0) {
        std::printf("MARK CHECK after phase %d (%s): look at the mark on the shaft now, pausing %" PRIu32 " s\n", index,
                    ph.name, ph.pause_after_ms / 1000U);
        std::fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(ph.pause_after_ms));
    }
#endif
    vTaskDelay(pdMS_TO_TICKS(1500));
}

/// Internal RAM (the ring, the descriptors and the network stack all live there) at one stage of
/// the run. `min ever` is the lowest the free heap has been since boot, which is what decides
/// whether the ring fits beside the network stack. The caps are INTERNAL | 8BIT for the plain
/// heap and DMA for what the ring itself needs (experiment 5 of #12).
void printHeap(const char* stage)
{
    std::printf("  RAM at %s: internal free %u B (largest block %u B, lowest since boot %u B),"
                " DMA-capable free %u B, PSRAM free %u B\n",
                stage, static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                static_cast<unsigned>(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_DMA)),
                static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
}

void selfTestSqrt()
{
    float worst = 0.0F;
    for (uint32_t j = 1; j <= 200000; j += 7) {
        const float x = static_cast<float>(j) / 80000.0F;
        const float ref = std::sqrt(x);
        const float err = (iramSqrt(x) - ref) / ref;
        if (err > worst) {
            worst = err;
        }
        if (-err > worst) {
            worst = -err;
        }
    }
    std::printf("iramSqrt worst relative error against libm: %.2e\n", static_cast<double>(worst));
}

}  // namespace

extern "C" void app_main()
{
    // Under the network load this task's default priority starved its own polling loop for
    // seconds (phases overran by up to 7 s). It only sleeps and prints.
    vTaskPrioritySet(nullptr, 10);
    gpio_config_t cfg{};
    cfg.pin_bit_mask = (1ULL << static_cast<uint32_t>(DRIVER_ENABLE)) |
                       (1ULL << static_cast<uint32_t>(MARKER));
    cfg.mode = GPIO_MODE_OUTPUT;
    gpio_config(&cfg);
    gpio_set_level(DRIVER_ENABLE, 1);
    gpio_set_level(MARKER, 0);

    std::printf("\n=== step-generation experiment 3: ring under load, plan %d ===\n", PLAN);
    std::printf("DRIVER_ENABLE (GPIO 8) held high: drivers disabled. No motors.\n");
    std::printf("CAN load: %s\n",
                EXP3_CAN ? "on (GPIO 14/21, toolhead must be off the bus)" : "off");
    std::printf("analyser map: D0 STEP_X D1 DIR_X D2 STEP_Y D3 DIR_Y D4 STEP_Z D5 DIR_Z D6 EN D7 marker\n");
    esp_log_level_set("esp_twai", ESP_LOG_NONE);  // bus-off errors flooded the console
    selfTestSqrt();
    printHeap("boot");

#if EXP7
    g_go = true;
#else
    startNetwork();
    printHeap("the network started (WiFi station and HTTP server, not yet joined)");
#endif
    xTaskCreatePinnedToCore(setupStreamCore1, "setup1", 4096, xTaskGetCurrentTaskHandle(), 5,
                            nullptr, 1);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    std::printf("  ring: %u buffers of %u B = %u KB, descriptors %u B\n",
                static_cast<unsigned>(RING_BUFS), static_cast<unsigned>(BUF_BYTES),
                static_cast<unsigned>(RING_BUFS * BUF_BYTES / 1024U),
                static_cast<unsigned>(RING_BUFS * sizeof(dma_descriptor_t)));
    printHeap("the ring allocated");

#if !EXP7
    for (int i = 0; i < 300 && !g_have_ip; ++i) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (!g_have_ip) {
        std::printf("no IP address after 30 s: check src/exp3/wifi_credentials.h (2.4 GHz network)\n");
    } else {
        std::printf("joined the network, board at %s\n", g_ip);
    }
    printHeap("the network joined");
#if EXP8
    // Read again when the print path starts, after /go.
    bool sd_ok = false;
    bool tmc_ok = false;
    {
        sdmmc_card_t* card = nullptr;
        sd_ok = mountSd(&card);
        std::printf("EXP8: SD card %s\n", sd_ok ? "mounted" : "NOT MOUNTED");
        tmc_ok = tmcInit();
        std::printf("EXP8: TMC drivers %s\n", tmc_ok ? "answer" : "DO NOT ANSWER");
        const bool neo_ok = neoInit();
        std::printf("EXP8: NeoPixel RMT %s\n", neo_ok ? "ready" : "NOT READY");
        xTaskCreatePinnedToCore(wsTask, "ws", 4096, nullptr, 4, nullptr, 0);
        if (neo_ok) {
            xTaskCreatePinnedToCore(neoTask, "neo", 3072, nullptr, 3, nullptr, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(3000));
        printHeap("every subsystem up but the print path, which starts with the run");
        printInventory();
    }
#endif
#else
    const bool tmc_ready = tmcInit();
    xTaskCreatePinnedToCore(tmcTrafficTask, "tmc_traffic", 4096, nullptr, 3, nullptr, 0);
#endif
    std::printf("waiting for the load script (GET /go), up to 600 s\n");
    std::fflush(stdout);
    for (int i = 0; i < 6000 && !g_go; ++i) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (!g_go) {
        std::printf("no /go received: nothing was run\n");
    } else {
        std::printf("go received; the first phase starts in 2 s\n");
        std::fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(2000));
        int index = 0;
#if EXP7
        if (!tmc_ready) {
            std::printf("FATAL the TMC drivers are not ready: no phase runs and the driver enable stays high\n");
        } else
#endif
#if EXP8
        std::printf("EXP8 options: can %d, stream %d, secs %d, stats %d, layout %d, estop %d\n",
                    static_cast<int>(g_opt_can), static_cast<int>(g_opt_stream), static_cast<int>(g_opt_secs),
                    static_cast<int>(g_opt_stats), static_cast<int>(g_opt_layout), static_cast<int>(g_opt_estop));
        {
            // The print path starts here because its cores come from the options of /go.
            const BaseType_t driver_core = g_opt_layout == 1 ? 1 : 0;   // SD read, TMC poll
            const BaseType_t compute_core = g_opt_layout == 0 ? 0 : 1;  // parser, planner, consumer
            if (sd_ok && gcodeBufferInit()) {
                xTaskCreatePinnedToCore(sdTask, "sd", 6144, nullptr, 5, nullptr, driver_core);
                xTaskCreatePinnedToCore(parserTask, "parser", 4096, nullptr, 4, nullptr, compute_core);
            } else {
                std::printf("EXP8: no SD task (card or G-code buffer)\n");
            }
            xTaskCreatePinnedToCore(plannerTask, "planner", 4096, nullptr, 4, nullptr, compute_core);
            xTaskCreatePinnedToCore(blockConsumerTask, "consumer", 3072, nullptr, 5, nullptr, compute_core);
            if (tmc_ok) {
                xTaskCreatePinnedToCore(tmcPollTask, "tmcpoll", 4096, nullptr, 4, nullptr, driver_core);
            }
            if (g_opt_stats != 0) {
                xTaskCreatePinnedToCore(statsTask, "stats", 6144, nullptr, 6, nullptr, 0);
            }
            if (g_opt_estop != 0) {
                xTaskCreatePinnedToCore(estopTimerTask, "estop", 3072, nullptr, 5, nullptr, g_opt_estop == 2 ? 1 : 0);
            }
            vTaskDelay(pdMS_TO_TICKS(500));
            printHeap("the print path started");
        }
        if (g_opt_stream == 0) {
            // No step stream: the other subsystems alone for a while, the watchdog still watching.
            g_loads = static_cast<uint8_t>(g_opt_can != 0 ? LOAD_CAN : 0);
            vTaskDelay(pdMS_TO_TICKS(static_cast<uint32_t>(g_opt_secs) * 1000U));
        } else
#endif
        for (const Phase& ph : PHASES) {
            runPhase(index++, ph);
        }
        printHeap("the end of the run");
    }
    std::printf("\n=== experiment 3 complete; reset the board to run again ===\n");
    std::fflush(stdout);
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        std::printf("[idle]\n");
        std::fflush(stdout);
    }
}
