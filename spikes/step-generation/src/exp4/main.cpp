// Step-generation spike, experiment 4 (issue #12): fail-safe. Throwaway.
//
// Three axes at a 2 MHz step clock from the ring of experiments 2 and 3 (64 x 1 KB), filled by
// integer maths in the cache-safe GDMA end-of-frame interrupt on core 1. No network, no CAN.
// The logic analyser is the judge of every timing claim; the numbers printed here are the
// on-chip cross-checks. The marker (GPIO 2) rises inside the same critical section (or
// interrupt) that starts each event, so the analyser has a time reference (tools/analyze_exp4.py).
//
// Part A, underrun: the fill interrupt stops refilling at a pseudo-random buffer and the
//   stream plays out what was committed. Is the descriptor error flagged, where do the pins
//   rest, does the count match what was handed to the ring, does anything replay? The last
//   committed byte is chosen to have a STEP lane low in one group and high in the other.
// Part B, e-stop: an abort request raises the marker and stops the stream at once, from a task
//   on core 0 and from a GPTimer interrupt, at 40,000 and 80,000 steps/s, with four orders of
//   the stop actions (see abortNow). The criterion is the last STEP edge within 100 us of the
//   marker (analyser); the chip records request-to-return.
// Part C, position recovery (evidence for issue #32): after each abort the code reads the
//   GDMA descriptor registers and FIFO counts, reconstructs which byte the pins had reached,
//   counts the STEP rising edges below that byte and compares with PCNT. Whether the result
//   can be exact depends on assumptions that are checked by the data (see "Assumptions").
//
// After every abort and every underrun the stream is restarted from scratch with a new DIR
// pattern and its first STEP 4 us after the first byte, so the analyser can check DIR setup and
// hold at the restart, and PCNT is checked against the commanded count of that move.
//
// Safety: no motors. DRIVER_ENABLE (GPIO 8) is driven high first and never driven low.
// Pins: docs/architecture/hardware.md. The idle watchdog setting is that of sdkconfig.defaults;
// nothing beyond it is disabled.
//
// Assumptions this code makes about undocumented behaviour (each is confirmed or refuted by
// the run's own output, as noted):
//  1. lcd_ll_stop() (LCD_CAM lcd_user.lcd_start = 0) halts the bus clock and the data lanes
//     keep, or drop to, a defined level. Refuted if STEP edges continue after the stop
//     (analyser) or the lanes read high after the stop ("high@stop" in the per-rep line).
//  2. Forcing a STEP pad low through the GPIO matrix (output signal 256, level 0) is
//     immediate. Confirmed by the analyser: no STEP edge after the force.
//  3. The GDMA "current descriptor" register (out.state.dscr_addr) names the descriptor
//     whose data is being read, so everything before it was read into the FIFOs. The code does
//     not trust this: it fits a constant FIFO lag D to the PCNT counts of the whole group
//     and reports whether one constant exists (position model, below).
//  4. The lag between "read from memory" and "clocked out of the pins" is a constant number of
//     bytes D (the FIFO is always full while streaming). A group whose per-rep D intervals do
//     not intersect refutes it, and the spread is the bound on the position error.

#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include <driver/gpio.h>
#include <driver/gptimer.h>
#include <driver/pulse_cnt.h>
#include <esp_attr.h>
#include <esp_cpu.h>
#include <esp_heap_caps.h>
#include <esp_partition.h>
#include <esp_private/gdma.h>
#include <esp_private/periph_ctrl.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <hal/dma_types.h>
#include <hal/lcd_ll.h>
#include <hal/lcd_periph.h>
#include <soc/gdma_struct.h>
#include <soc/gpio_reg.h>
#include <soc/gpio_sig_map.h>
#include <soc/lcd_cam_struct.h>
#include <soc/soc.h>

// EXP4_FLASH=1 (#61): a task on core 0 erases and writes the `scratch` partition all the time,
// so an abort can land inside a flash operation. Each abort prints whether one was running and
// how late it ran against its planned time. Needs partitions_exp6.csv (exp4_flash environments).
#ifndef EXP4_FLASH
#define EXP4_FLASH 0
#endif
// EXP4_D=1 (#32): part D only. The abort is requested by a rising edge on the X_MIN pin (GPIO 11), as a homing
// trigger would, instead of by the timer or a task. The marker pad (GPIO 2) is wired to GPIO 11 and the timer only
// raises it, so the analyser's t = 0 is the trigger edge itself. Needs CONFIG_GPIO_ISR_IRAM_SAFE (exp4_homing.defaults).
#ifndef EXP4_D
#define EXP4_D 0
#endif
#ifndef EXP4_A_REPS
#define EXP4_A_REPS 12
#endif
#ifndef EXP4_B_REPS
#define EXP4_B_REPS 25
#endif

namespace
{

constexpr int AXES = 3;
// In DRAM, not const: abortNow() reads it, and a const array is .rodata, which sits in flash
// behind the cache. With the GPTimer interrupt IRAM-safe the abort runs during a flash operation
// with the cache off, and that read faulted into a watchdog reset (#61).
DRAM_ATTR gpio_num_t STEP_PINS[AXES] = {GPIO_NUM_15, GPIO_NUM_6, GPIO_NUM_4};
constexpr gpio_num_t DIR_PINS[AXES] = {GPIO_NUM_16, GPIO_NUM_7, GPIO_NUM_5};
constexpr gpio_num_t DRIVER_ENABLE = GPIO_NUM_8;
constexpr gpio_num_t MARKER = GPIO_NUM_2;

constexpr uint32_t STEP_GPIO_MASK = (1U << 15U) | (1U << 6U) | (1U << 4U);
constexpr uint32_t MARKER_GPIO_MASK = 1U << 2U;
constexpr uint8_t STEP_LANES = 0x07U;  // bus lanes 0..2 are STEP X, Y, Z; 3..5 are DIR X, Y, Z

// DIR patterns, alternated between a stream and its restart so that every DIR lane changes
// at every restart: X and Z high, then Y high only.
constexpr uint8_t DIR_PATTERN[2] = {(1U << 3U) | (1U << 5U), 1U << 4U};

constexpr uint32_t STEP_CLOCK_HZ = 2000000;
constexpr uint32_t PULSE_TICKS = 4;  // 2 us
constexpr std::size_t BUF_BYTES = 1024;
constexpr std::size_t RING_BUFS = 64;
// Descriptor granularity inside a buffer. The hardware reports the descriptor it is on, so
// the finer the descriptors the finer the position: 64 B is 32 us, 0.6 step at R. Only the
// last descriptor of a buffer carries EOF, so there is still one interrupt per buffer.
constexpr std::size_t DESC_BYTES = 64;
constexpr std::size_t DESCS_PER_BUF = BUF_BYTES / DESC_BYTES;
constexpr std::size_t N_DESC = RING_BUFS * DESCS_PER_BUF;
// The last consumed buffers are not refilled, so that the bytes the pins are still clocking
// out (a FIFO's worth behind the DMA) can be read back from the ring for part C. This costs
// 2 of 64 buffers of lookahead and is the only change to the fill path against experiment 3.
constexpr uint32_t HOLDBACK = 2;
constexpr uint32_t CPU_MHZ = 240;
constexpr uint32_t LCD_SOURCE_HZ = 160000000;
constexpr uint32_t R = 40000;  // design rate, steps/s per axis
constexpr uint32_t FIRST_STEP_TICKS = 8;  // 4 us after the first byte: the DIR setup test

constexpr uint32_t MARK_ABORT_US = 3000;    // marker high for an abort or underrun event
constexpr uint32_t MARK_RESTART_US = 1000;  // marker high for a restart
constexpr uint32_t MARK_GROUP_US = 20;      // group id burst: N pulses of 20 us

static_assert(BUF_BYTES % DESC_BYTES == 0, "descriptors tile a buffer");
static_assert(DESC_BYTES <= 4095, "GDMA descriptor limit");
static_assert(sizeof(dma_descriptor_t) == 12, "the position code maps addresses by this size");

// ---- Shared state -------------------------------------------------------------------------

dma_descriptor_t* g_desc = nullptr;
uint8_t* g_ring = nullptr;
gdma_channel_handle_t g_dma = nullptr;
int g_dma_ch = 0;
pcnt_unit_handle_t g_pcnt[AXES] = {};
gptimer_handle_t g_timer = nullptr;
int g_step_sig[AXES] = {};
portMUX_TYPE g_lock = portMUX_INITIALIZER_UNLOCKED;

volatile uint32_t g_consumed = 0;
volatile uint32_t g_errors = 0;
volatile uint32_t g_late = 0;
volatile bool g_fill_enabled = false;
volatile int64_t g_t_err_us = 0;
uint64_t g_next_abs = 0;
uint8_t g_dir_bits = 0;
int64_t g_t0_us = 0;
bool g_step_forced = false;

// Per ring slot: which absolute buffer it holds, the number of steps started before it, and
// which STEP lanes were already high on entering it (a pulse straddling the boundary).
volatile uint64_t g_slot_abs[RING_BUFS] = {};
uint32_t g_before[RING_BUFS][AXES] = {};
uint8_t g_prev_mask[RING_BUFS] = {};

// Underrun control (part A), set by the task, used by the interrupt.
volatile bool g_skip_armed = false;
volatile uint32_t g_skip_at = 0;
volatile uint32_t g_skip_want_high = 0;
volatile bool g_skip_done = false;
volatile int64_t g_t_skip_us = 0;
volatile uint64_t g_skip_next_abs = 0;
volatile uint32_t g_skip_consumed = 0;

struct Axis
{
    uint32_t v;
    uint32_t n_total;
    uint32_t k;
    uint32_t carry;
    uint64_t next_tick;
    uint32_t q;
    uint32_t r;
    uint32_t rem;
    uint64_t cum;
    uint64_t base;
};
Axis g_axis[AXES] = {};
uint64_t g_end_tick = 0;

// What the abort path records, written in the critical section or interrupt that aborts.
struct StopSnap
{
    uint32_t t_req;       // CPU cycles, same core as t_ret
    uint32_t t_ret;
    uint32_t irq_ticks;   // GPTimer ticks (10 MHz) from the alarm to the callback; 0 for a task
    uint32_t t_trig;      // CPU cycles when the trigger edge was written (EXP4_D)
    uint32_t step_high;   // STEP pad bits (GPIO_IN) when the force-low write executed
    uint32_t dscr_addr;   // out.state.dscr_addr, 18 bits
    uint32_t dscr;        // out.dscr, the prefetched descriptor
    uint32_t dscr_bf0;
    uint32_t dscr_bf1;
    uint32_t eof_addr;
    uint32_t fifo_l1;
    uint32_t fifo_l2;
    uint32_t fifo_l3;
    uint32_t fsm_park;
    uint32_t consumed;
    uint32_t flash_busy;  // a flash operation was running when the abort began (EXP4_FLASH)
    int64_t t_us;         // esp_timer time at the start of the abort
};
StopSnap g_snap = {};
volatile bool g_abort_done = false;
volatile uint32_t g_abort_mode = 0;
volatile bool g_via_pin = false;      // the timer only raises the trigger pad; the pin interrupt aborts (EXP4_D)
constexpr gpio_num_t TRIGGER_PIN = GPIO_NUM_11;  // X_MIN
volatile bool g_flash_busy = false;  // set by the flash task around each erase or write
int64_t g_abort_target_us = 0;       // when the abort was planned to start

// ---- Small helpers ------------------------------------------------------------------------

inline __attribute__((always_inline)) void markerHigh()
{
    REG_WRITE(GPIO_OUT_W1TS_REG, MARKER_GPIO_MASK);
}

inline __attribute__((always_inline)) void markerLow()
{
    REG_WRITE(GPIO_OUT_W1TC_REG, MARKER_GPIO_MASK);
}

uint32_t g_rng = 0x2F6E2B1DU;  // fixed seed: the same schedule on every run

uint32_t nextRandom()
{
    g_rng ^= g_rng << 13U;
    g_rng ^= g_rng >> 17U;
    g_rng ^= g_rng << 5U;
    return g_rng;
}

const char* levels(char (&out)[12])
{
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

void markGroup(int id)
{
    for (int i = 0; i < id; ++i) {
        markerHigh();
        esp_rom_delay_us(MARK_GROUP_US);
        markerLow();
        esp_rom_delay_us(MARK_GROUP_US);
    }
    vTaskDelay(pdMS_TO_TICKS(5));
}

// ---- Fill path: integer maths, IRAM and internal RAM only ----------------------------------

void IRAM_ATTR advance(Axis& ax)
{
    ++ax.k;
    if (ax.k > ax.n_total) {
        ax.next_tick = UINT64_MAX;
        return;
    }
    ax.cum += ax.q;
    ax.rem += ax.r;
    if (ax.rem >= ax.v) {
        ax.rem -= ax.v;
        ++ax.cum;
    }
    ax.next_tick = ax.base + ax.cum;
}

void IRAM_ATTR fillBuffer(uint64_t abs_index, std::size_t slot)
{
    uint8_t* buf = g_ring + slot * BUF_BYTES;
    const uint64_t b0 = abs_index * BUF_BYTES;
    const uint64_t b1 = b0 + BUF_BYTES;
    g_slot_abs[slot] = UINT64_MAX;
    uint32_t* w = reinterpret_cast<uint32_t*>(buf);
    const uint32_t pattern = static_cast<uint32_t>(g_dir_bits) * 0x01010101U;
    for (std::size_t i = 0; i < BUF_BYTES / 4; ++i) {
        w[i] = pattern;
    }
    uint8_t prev_mask = 0;
    for (int a = 0; a < AXES; ++a) {
        Axis& ax = g_axis[a];
        const uint8_t bit = static_cast<uint8_t>(1U << a);
        g_before[slot][a] = ax.k - 1U;
        if (ax.carry != 0) {
            prev_mask |= bit;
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
    g_prev_mask[slot] = prev_mask;
    g_slot_abs[slot] = abs_index;
}

uint32_t IRAM_ATTR refill()
{
    uint32_t done = 0;
    while (g_fill_enabled) {
        const std::size_t slot = static_cast<std::size_t>(g_next_abs % RING_BUFS);
        volatile dma_descriptor_t* last = &g_desc[slot * DESCS_PER_BUF + DESCS_PER_BUF - 1];
        if (last->dw0.owner != DMA_DESCRIPTOR_BUFFER_OWNER_CPU) {
            break;
        }
        // Keep the newest HOLDBACK consumed buffers readable (see HOLDBACK).
        if (g_next_abs >= RING_BUFS && g_next_abs - RING_BUFS + HOLDBACK >= g_consumed) {
            break;
        }
        fillBuffer(g_next_abs, slot);
        __sync_synchronize();
        for (std::size_t k = 0; k < DESCS_PER_BUF; ++k) {
            g_desc[slot * DESCS_PER_BUF + k].dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        }
        ++g_next_abs;
        ++done;
    }
    return done;
}

bool IRAM_ATTR onEof(gdma_channel_handle_t, gdma_event_data_t*, void*)
{
    g_consumed = g_consumed + 1U;
    if (g_skip_armed && g_consumed >= g_skip_at && g_fill_enabled) {
        // Skip this refill and every later one, but only when the last committed byte has the
        // wanted STEP state; otherwise refill normally and decide again at the next buffer.
        const uint64_t last_abs = g_next_abs - 1;
        const uint8_t last_byte =
            g_ring[(last_abs % RING_BUFS) * BUF_BYTES + BUF_BYTES - 1];
        const uint32_t high = (last_byte & STEP_LANES) != 0 ? 1U : 0U;
        if (high == g_skip_want_high) {
            markerHigh();
            g_t_skip_us = esp_timer_get_time();
            g_skip_next_abs = g_next_abs;
            g_skip_consumed = g_consumed;
            g_fill_enabled = false;
            g_skip_armed = false;
            g_skip_done = true;
            return false;
        }
    }
    refill();
    return false;
}

bool IRAM_ATTR onDescrErr(gdma_channel_handle_t, gdma_event_data_t*, void*)
{
    if (g_errors == 0) {
        g_t_err_us = esp_timer_get_time();
    }
    g_errors = g_errors + 1U;
    return false;
}

// ---- Abort path ---------------------------------------------------------------------------

enum StopMode : uint32_t
{
    FORCE_FIRST = 0,  // STEP pads forced low, then LCD_CAM stop, then DMA stop
    LCD_FIRST = 1,    // LCD_CAM stop, then pads forced low, then DMA stop
    DMA_FIRST = 2,    // DMA stop, then LCD_CAM stop, then pads forced low
    LCD_RESET = 3,    // LCD_CAM stop + TX controller reset + async FIFO reset, then force, then DMA stop
};
const char* const MODE_NAME[4] = {"force-first", "lcd-first", "dma-first", "lcd-reset"};

/// Forces the three STEP pads low through the GPIO matrix: output register low, then the pad
/// switched from the LCD_CAM data signal to the plain GPIO output. Records which pads were
/// still high, which is how a pulse cut short is reported.
inline __attribute__((always_inline)) void forceStepLow(StopSnap& s)
{
    s.step_high = REG_READ(GPIO_IN_REG) & STEP_GPIO_MASK;
    REG_WRITE(GPIO_OUT_W1TC_REG, STEP_GPIO_MASK);
    for (int a = 0; a < AXES; ++a) {
        esp_rom_gpio_connect_out_signal(static_cast<uint32_t>(STEP_PINS[a]), SIG_GPIO_OUT_IDX, false,
                                        false);
    }
}

inline __attribute__((always_inline)) void snapshotDma(StopSnap& s)
{
    const auto& o = GDMA.channel[g_dma_ch].out;
    s.dscr_addr = o.state.dscr_addr;
    s.dscr = o.dscr;
    s.dscr_bf0 = o.dscr_bf0;
    s.dscr_bf1 = o.dscr_bf1;
    s.eof_addr = o.eof_des_addr;
    s.fifo_l1 = o.outfifo_status.outfifo_cnt_l1;
    s.fifo_l2 = o.outfifo_status.outfifo_cnt_l2;
    s.fifo_l3 = o.outfifo_status.outfifo_cnt_l3;
    s.fsm_park = o.link.park;
    s.consumed = g_consumed;
}

/// The e-stop. Runs in a critical section on core 0 or in a GPTimer interrupt on core 0. The
/// marker rises first, so it is the analyser's t = 0. Nothing here blocks or allocates.
void IRAM_ATTR abortNow(uint32_t mode)
{
    StopSnap& s = g_snap;
    s.t_req = esp_cpu_get_cycle_count();
    markerHigh();
    s.flash_busy = g_flash_busy;
    s.t_us = esp_timer_get_time();
    g_fill_enabled = false;  // the fill interrupt on core 1 stops refilling
    switch (mode) {
    case FORCE_FIRST:
        forceStepLow(s);
        lcd_ll_stop(&LCD_CAM);
        gdma_stop(g_dma);
        break;
    case LCD_FIRST:
        lcd_ll_stop(&LCD_CAM);
        forceStepLow(s);
        gdma_stop(g_dma);
        break;
    case DMA_FIRST:
        gdma_stop(g_dma);
        lcd_ll_stop(&LCD_CAM);
        forceStepLow(s);
        break;
    default:
        lcd_ll_stop(&LCD_CAM);
        lcd_ll_reset(&LCD_CAM);
        lcd_ll_fifo_reset(&LCD_CAM);
        forceStepLow(s);
        gdma_stop(g_dma);
        break;
    }
    s.t_ret = esp_cpu_get_cycle_count();
    snapshotDma(s);
    g_step_forced = true;
    g_abort_done = true;
}

bool IRAM_ATTR onTimer(gptimer_handle_t, const gptimer_alarm_event_data_t* ev, void*)
{
    g_snap.irq_ticks = static_cast<uint32_t>(ev->count_value - ev->alarm_value);
    if (g_via_pin) {
        g_snap.t_trig = esp_cpu_get_cycle_count();
        markerHigh();  // the edge reaches GPIO 11 through the jumper; the pin interrupt does the abort
        return false;
    }
    abortNow(g_abort_mode);
    return false;
}

// The homing trigger: the GPIO interrupt of X_MIN. In IRAM, through the IRAM-safe GPIO interrupt service.
void IRAM_ATTR onTriggerPin(void*)
{
    abortNow(g_abort_mode);
}

// ---- Generator and position model (task context) ------------------------------------------

void setupAxes(uint32_t v, uint32_t steps)
{
    static const uint32_t OFFSET_TICKS[AXES] = {0, 3, 7};
    for (int a = 0; a < AXES; ++a) {
        Axis& ax = g_axis[a];
        ax.v = v;
        ax.n_total = steps;
        ax.carry = 0;
        ax.q = STEP_CLOCK_HZ / v;
        ax.r = STEP_CLOCK_HZ % v;
        ax.rem = v / 2;
        ax.cum = 0;
        ax.base = FIRST_STEP_TICKS + OFFSET_TICKS[a];
        // Step 1 is at the base (the first step must come FIRST_STEP_TICKS after the first byte,
        // not one period later as in experiment 3): tick_j = base + floor(((j - 1) F + v / 2) / v).
        // advance() keeps cum and rem in step with that, from cum 0 and rem v / 2 at j = 1.
        ax.k = 1;
        ax.next_tick = ax.base;
    }
    g_end_tick = FIRST_STEP_TICKS + static_cast<uint64_t>(STEP_CLOCK_HZ) * steps / v;
}

/// Tick of step j (1-based) of axis a: the closed form of what advance() accumulates, with the
/// first step at the base. Used only after the fact, for the position model.
int64_t edgeTickOf(const Axis& ax, uint32_t j)
{
    if (j == 0) {
        return INT64_MIN;
    }
    if (j > ax.n_total) {
        return INT64_MAX;
    }
    const uint64_t n = static_cast<uint64_t>(j - 1) * STEP_CLOCK_HZ + ax.v / 2;
    return static_cast<int64_t>(ax.base + n / ax.v);
}

/// The same for the move that is set up now. The position model must not use this after the move
/// has been replaced by the restart move: it works on the copy kept in RepData (#32).
int64_t edgeTick(int a, uint32_t j)
{
    return edgeTickOf(g_axis[a], j);
}

/// Number of steps of the axis `ax` whose rising edge is at a byte index below p.
uint32_t countBefore(const Axis& ax, int64_t p)
{
    if (p <= static_cast<int64_t>(ax.base)) {
        return 0;
    }
    uint64_t j = (static_cast<uint64_t>(p) - ax.base) * ax.v / STEP_CLOCK_HZ;
    if (j > ax.n_total) {
        j = ax.n_total;
    }
    while (j < ax.n_total && edgeTickOf(ax, static_cast<uint32_t>(j) + 1U) < p) {
        ++j;
    }
    while (j > 0 && edgeTickOf(ax, static_cast<uint32_t>(j)) >= p) {
        --j;
    }
    return static_cast<uint32_t>(j);
}

/// The same count read from the ring bytes: rising edges of lane a below byte p, from the
/// per-slot step count at the start of the buffer plus a scan of the buffer. -1 if the buffer
/// containing p is no longer in the ring.
int ringCountBefore(int a, int64_t p)
{
    if (p <= 0) {
        return 0;
    }
    const uint64_t abs_buf = static_cast<uint64_t>(p - 1) / BUF_BYTES;
    const uint32_t off = static_cast<uint32_t>(p - static_cast<int64_t>(abs_buf * BUF_BYTES));
    const std::size_t slot = static_cast<std::size_t>(abs_buf % RING_BUFS);
    if (g_slot_abs[slot] != abs_buf) {
        return -1;
    }
    const uint8_t bit = static_cast<uint8_t>(1U << a);
    const uint8_t* b = g_ring + slot * BUF_BYTES;
    int n = static_cast<int>(g_before[slot][a]);
    bool prev = (g_prev_mask[slot] & bit) != 0;
    for (uint32_t i = 0; i < off; ++i) {
        const bool cur = (b[i] & bit) != 0;
        if (cur && !prev) {
            ++n;
        }
        prev = cur;
    }
    return n;
}

/// Absolute descriptor number for a descriptor address read from a GDMA register, or -1.
/// `mask` is 0x3FFFF for the 18-bit register and 0xFFFFFFFF for the others. The ring lap is
/// the one nearest to the number of buffers consumed.
int64_t absDescriptor(uint32_t addr, uint32_t mask, uint32_t consumed)
{
    const uint32_t base = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(g_desc));
    const uint32_t delta = (addr - base) & mask;
    if (delta % sizeof(dma_descriptor_t) != 0) {
        return -1;
    }
    const uint32_t idx = delta / static_cast<uint32_t>(sizeof(dma_descriptor_t));
    if (idx >= N_DESC) {
        return -1;
    }
    const int64_t slot = idx / DESCS_PER_BUF;
    int64_t ab = static_cast<int64_t>(consumed) - static_cast<int64_t>(consumed % RING_BUFS) + slot;
    if (ab - static_cast<int64_t>(consumed) > static_cast<int64_t>(RING_BUFS / 2)) {
        ab -= RING_BUFS;
    } else if (static_cast<int64_t>(consumed) - ab > static_cast<int64_t>(RING_BUFS / 2)) {
        ab += RING_BUFS;
    }
    return ab * static_cast<int64_t>(DESCS_PER_BUF) + (idx % DESCS_PER_BUF);
}

// ---- Peripheral setup (as experiment 3) ---------------------------------------------------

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
    esp_rom_gpio_connect_out_signal(static_cast<uint32_t>(pin), static_cast<uint32_t>(signal), false,
                                    false);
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
        g_step_sig[a] = sig.data_sigs[a];
        routeOutput(STEP_PINS[a], sig.data_sigs[a]);
        routeOutput(DIR_PINS[a], sig.data_sigs[AXES + a]);
    }
    g_desc = static_cast<dma_descriptor_t*>(
        heap_caps_aligned_calloc(16, N_DESC, sizeof(dma_descriptor_t), MALLOC_CAP_DMA));
    g_ring = static_cast<uint8_t*>(heap_caps_aligned_calloc(16, RING_BUFS * BUF_BYTES, 1, MALLOC_CAP_DMA));
    assert(g_desc != nullptr && g_ring != nullptr);

    PERIPH_RCC_ACQUIRE_ATOMIC(PERIPH_LCD_CAM_MODULE, ref_count)
    {
        if (ref_count == 0) {
            lcd_ll_enable_bus_clock(0, true);
            lcd_ll_reset_register(0);
        }
    }
    gdma_channel_alloc_config_t alloc{};
    alloc.flags.isr_cache_safe = 1;  // as experiment 3: the fill interrupt must not wait on the cache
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
    ESP_ERROR_CHECK(gdma_get_channel_id(g_dma, &g_dma_ch));
    xTaskNotifyGive(static_cast<TaskHandle_t>(done_task));
    vTaskDelete(nullptr);
}

void linkRing()
{
    for (std::size_t i = 0; i < N_DESC; ++i) {
        g_desc[i].dw0.size = DESC_BYTES;
        g_desc[i].dw0.length = DESC_BYTES;
        g_desc[i].dw0.suc_eof = ((i + 1) % DESCS_PER_BUF == 0) ? 1 : 0;
        g_desc[i].dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_CPU;
        g_desc[i].buffer = g_ring + i * DESC_BYTES;
        g_desc[i].next = &g_desc[(i + 1) % N_DESC];
    }
    for (std::size_t i = 0; i < RING_BUFS; ++i) {
        g_slot_abs[i] = UINT64_MAX;
    }
}

// ---- Starting and stopping a stream -------------------------------------------------------

/// Everything up to, but not including, the start: a clean LCD_CAM, a fresh ring primed with the
/// new move, PCNT cleared, the STEP pads handed back to LCD_CAM if an abort had forced them.
/// The PCNT clear comes before the pads are reconnected, so a glitch on the reconnect is counted.
void prepareMove(uint32_t v, uint32_t steps, uint8_t dir_bits)
{
    g_fill_enabled = false;
    g_skip_armed = false;
    g_skip_done = false;
    g_abort_done = false;
    g_dir_bits = dir_bits;
    configureLcd();  // LCD_CAM TX reset and async FIFO reset: no byte of the last stream survives
    setupAxes(v, steps);
    linkRing();
    gdma_reset(g_dma);
    g_consumed = 0;
    g_errors = 0;
    g_late = 0;
    g_t_err_us = 0;
    g_next_abs = 0;
    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_clear_count(g_pcnt[a]);
    }
    if (g_step_forced) {
        for (int a = 0; a < AXES; ++a) {
            esp_rom_gpio_connect_out_signal(static_cast<uint32_t>(STEP_PINS[a]),
                                            static_cast<uint32_t>(g_step_sig[a]), false, false);
        }
        g_step_forced = false;
    }
    g_fill_enabled = true;
    refill();  // prime the whole ring; the interrupt is not running yet
}

/// Starts the stream. With `mark`, the marker rises in the same critical section that starts it.
void beginStream(bool mark)
{
    ESP_ERROR_CHECK(gdma_start(g_dma, reinterpret_cast<intptr_t>(&g_desc[0])));
    portENTER_CRITICAL(&g_lock);
    if (mark) {
        markerHigh();
    }
    g_t0_us = esp_timer_get_time();
    lcd_ll_start(&LCD_CAM);
    portEXIT_CRITICAL(&g_lock);
}

/// A normal end or a clean stop between experiments (not an abort).
void stopQuiet()
{
    g_fill_enabled = false;
    lcd_ll_stop(&LCD_CAM);
    gdma_stop(g_dma);
}

void readPcnt(int (&counts)[AXES])
{
    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_get_count(g_pcnt[a], &counts[a]);
    }
}

/// Restart after an abort or an underrun: a new DIR pattern, a short constant-rate move, the
/// marker high for MARK_RESTART_US, then PCNT against the commanded count.
bool restartAndVerify(uint32_t rate, uint8_t dir_bits, const char* label)
{
    const uint32_t steps = rate / 20U;  // 50 ms
    prepareMove(rate, steps, dir_bits);
    beginStream(true);
    esp_rom_delay_us(MARK_RESTART_US);
    markerLow();
    const uint32_t stop_after =
        static_cast<uint32_t>((g_end_tick + STEP_CLOCK_HZ / 50) / BUF_BYTES) + 2U;
    const int64_t deadline = g_t0_us + 1000000;
    while (g_consumed < stop_after && g_errors == 0 && esp_timer_get_time() < deadline) {
        vTaskDelay(1);
    }
    stopQuiet();
    int counts[AXES] = {};
    readPcnt(counts);
    bool ok = g_errors == 0 && g_late == 0;
    for (int a = 0; a < AXES; ++a) {
        ok = ok && static_cast<uint32_t>(counts[a]) == steps;
    }
    char lv[12];
    std::printf("  restart (%s): DIR pattern %02X, %" PRIu32 " steps/axis, PCNT %d/%d/%d, descr_err %" PRIu32
                ", late %" PRIu32 ", pads after %s  %s\n",
                label, static_cast<unsigned>(dir_bits >> 3U), steps, counts[0], counts[1], counts[2],
                g_errors, g_late, levels(lv), ok ? "ok" : "MISMATCH");
    return ok;
}

// ---- Part A: underrun ---------------------------------------------------------------------

struct PartAStat
{
    uint32_t reps;
    uint32_t err_flagged;
    uint32_t pcnt_equal_handed;
    uint32_t replay_seen;
    uint32_t pads_low;
    uint32_t restart_ok;
};

PartAStat runPartA(bool last_high, int reps)
{
    PartAStat st{};
    for (int i = 0; i < reps; ++i) {
        const uint8_t dir = DIR_PATTERN[i & 1];
        prepareMove(R, R * 30U, dir);  // 30 s of steps: the move never ends on its own
        g_skip_want_high = last_high ? 1U : 0U;
        g_skip_at = 100U + nextRandom() % 200U;  // 51 .. 154 ms into the stream
        g_skip_armed = true;
        beginStream(false);
        const int64_t t_limit = g_t0_us + 2000000;
        while (!g_skip_done && esp_timer_get_time() < t_limit) {
            vTaskDelay(1);
        }
        if (!g_skip_done) {
            stopQuiet();
            std::printf("A rep %02d: the skip never happened (no buffer with the wanted last byte)\n", i);
            continue;
        }
        esp_rom_delay_us(MARK_ABORT_US);
        markerLow();
        const int64_t t_wait = g_t_skip_us + 300000;
        while (g_errors == 0 && esp_timer_get_time() < t_wait) {
            vTaskDelay(1);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
        char lv1[12];
        char lv2[12];
        int c1[AXES] = {};
        int c2[AXES] = {};
        readPcnt(c1);
        levels(lv1);
        const uint32_t eof1 = g_consumed;
        vTaskDelay(pdMS_TO_TICKS(150));
        readPcnt(c2);
        levels(lv2);
        const uint32_t eof2 = g_consumed;

        const int64_t end_byte = static_cast<int64_t>(g_skip_next_abs * BUF_BYTES);
        int handed[AXES] = {};
        for (int a = 0; a < AXES; ++a) {
            handed[a] = ringCountBefore(a, end_byte);
        }
        const uint32_t committed = static_cast<uint32_t>(g_skip_next_abs) - g_skip_consumed;
        const double buf_ms = static_cast<double>(BUF_BYTES) * 1000.0 / STEP_CLOCK_HZ;
        const double err_after_ms =
            g_errors != 0 ? static_cast<double>(g_t_err_us - g_t_skip_us) / 1000.0 : -1.0;
        const bool equal = c2[0] == handed[0] && c2[1] == handed[1] && c2[2] == handed[2];
        const bool replay = c2[0] != c1[0] || c2[1] != c1[1] || c2[2] != c1[2] || eof2 != eof1 ||
                            std::strcmp(lv1, lv2) != 0;
        const bool pads_low = std::strncmp(lv2, "000", 3) == 0;
        std::printf("A rep %02d last byte STEP %s: skip at EOF %" PRIu32 ", %" PRIu32
                    " buffers ahead of the read point (plays %.1f to %.1f ms after the marker)\n",
                    i, last_high ? "HIGH" : "low", g_skip_consumed, committed,
                    (committed - 1) * buf_ms, committed * buf_ms);
        std::printf("  descr_err %" PRIu32 " (first %.2f ms after the marker); pads +20 ms %s, +170 ms %s\n",
                    g_errors, err_after_ms, lv1, lv2);
        std::printf("  PCNT %d/%d/%d at +20 ms, %d/%d/%d at +170 ms; handed to the ring %d/%d/%d: %s;"
                    " EOF count %" PRIu32 " -> %" PRIu32 " (replay %s)\n",
                    c1[0], c1[1], c1[2], c2[0], c2[1], c2[2], handed[0], handed[1], handed[2],
                    equal ? "equal" : "DIFFERENT", eof1, eof2, replay ? "SEEN" : "no");
        ++st.reps;
        st.err_flagged += g_errors != 0 ? 1U : 0U;
        st.pcnt_equal_handed += equal ? 1U : 0U;
        st.replay_seen += replay ? 1U : 0U;
        st.pads_low += pads_low ? 1U : 0U;
        stopQuiet();
        st.restart_ok += restartAndVerify(R, DIR_PATTERN[(i + 1) & 1], "after underrun") ? 1U : 0U;
        std::fflush(stdout);
    }
    return st;
}

// ---- Parts B and C: e-stop and position recovery -------------------------------------------

struct RepData
{
    bool valid;
    int64_t bmin;  // bytes read into the FIFOs by the DMA, at least (start of the current descriptor)
    uint32_t fifo;  // bytes in the GDMA FIFOs
    int counts[AXES];
    int64_t plo;  // PCNT-implied bounds of the byte the pins had reached
    int64_t phi;
    uint32_t stop_cycles;
    uint32_t irq_ticks;
    uint32_t step_high;
    // The generator of the aborted move and the ring's own step count at the descriptor start,
    // both taken at the abort: the group is evaluated after its last restart, which has replaced
    // g_axis and overwritten the ring, so the model cannot read either at that point (#32).
    Axis axis[AXES];
    int ring_bmin[AXES];
};

struct Fit
{
    bool ok;
    int64_t dlo;
    int64_t dhi;
    int64_t mid;
};

Fit fitLag(const RepData* r, int first, int last, bool use_fifo)
{
    Fit f{};
    f.dlo = INT64_MIN;
    f.dhi = INT64_MAX;
    int used = 0;
    for (int i = first; i < last; ++i) {
        if (!r[i].valid || r[i].plo > r[i].phi) {
            continue;
        }
        const int64_t adj = use_fifo ? static_cast<int64_t>(r[i].fifo) : 0;
        const int64_t lower = r[i].bmin - adj - r[i].phi;
        const int64_t upper = r[i].bmin + static_cast<int64_t>(DESC_BYTES) - adj - r[i].plo;
        f.dlo = lower > f.dlo ? lower : f.dlo;
        f.dhi = upper < f.dhi ? upper : f.dhi;
        ++used;
    }
    f.ok = used > 0 && f.dlo <= f.dhi;
    f.mid = used > 0 ? (f.dlo + f.dhi) / 2 : 0;
    return f;
}

struct EvalStat
{
    uint32_t n;
    uint32_t in_range;
    uint32_t exact_window;   // the computed range is a single count
    uint32_t exact_equal;    // ... and PCNT equals it
    uint32_t diff_hist[7];   // PCNT - computed (mid), -3 .. +3; the ends collect the tails
    uint32_t ring_checked;   // axis-counts whose ring scan was available
    uint32_t ring_mismatch;  // ring scan and generator count disagree
};

void evalRep(const RepData& r, int64_t lag, bool use_fifo, EvalStat& st, int (&mid)[AXES],
             int (&lo)[AXES], int (&hi)[AXES])
{
    const int64_t adj = use_fifo ? static_cast<int64_t>(r.fifo) : 0;
    const int64_t p_lo = r.bmin - adj - lag;
    const int64_t p_hi = p_lo + static_cast<int64_t>(DESC_BYTES);
    const int64_t p_mid = p_lo + static_cast<int64_t>(DESC_BYTES / 2);
    for (int a = 0; a < AXES; ++a) {
        lo[a] = static_cast<int>(countBefore(r.axis[a], p_lo));
        hi[a] = static_cast<int>(countBefore(r.axis[a], p_hi));
        mid[a] = static_cast<int>(countBefore(r.axis[a], p_mid));
        // Ring against generator, at the descriptor start (the only point the ring was read at).
        if (r.ring_bmin[a] >= 0) {
            ++st.ring_checked;
            if (r.ring_bmin[a] != static_cast<int>(countBefore(r.axis[a], r.bmin))) {
                ++st.ring_mismatch;
            }
        }
        ++st.n;
        const bool in_range = r.counts[a] >= lo[a] && r.counts[a] <= hi[a];
        st.in_range += in_range ? 1U : 0U;
        if (lo[a] == hi[a]) {
            ++st.exact_window;
            st.exact_equal += (r.counts[a] == lo[a]) ? 1U : 0U;
        }
        int d = r.counts[a] - mid[a];
        d = d < -3 ? -3 : (d > 3 ? 3 : d);
        ++st.diff_hist[d + 3];
    }
}

struct GroupStat
{
    const char* ctx;
    uint32_t rate;
    uint32_t mode;
    uint32_t reps;
    uint32_t cut_pulses;       // a STEP pad was still high when it was forced low
    uint32_t stop_min_x100;    // request to return, 10 ns units
    uint32_t stop_max_x100;
    uint64_t stop_sum_x100;
    uint32_t irq_max_ticks;
    Fit fit_a;
    Fit fit_b;
    EvalStat held_a;
    EvalStat held_b;
};
GroupStat g_stats[16] = {};
int g_n_stats = 0;

void printHist(const EvalStat& st)
{
    std::printf("[<=-3 %" PRIu32 ", -2 %" PRIu32 ", -1 %" PRIu32 ", 0 %" PRIu32 ", +1 %" PRIu32 ", +2 %" PRIu32
                ", >=+3 %" PRIu32 "]",
                st.diff_hist[0], st.diff_hist[1], st.diff_hist[2], st.diff_hist[3], st.diff_hist[4],
                st.diff_hist[5], st.diff_hist[6]);
}

void runAbortRep(bool isr_ctx, uint32_t rate, uint32_t mode, int rep, RepData& rd)
{
    const uint8_t dir = DIR_PATTERN[rep & 1];
    prepareMove(rate, rate * 30U, dir);
    const uint32_t delay_us = 30000U + nextRandom() % 120000U;  // 30 .. 150 ms into the move
    g_abort_mode = mode;
    g_snap = StopSnap{};
    g_abort_target_us = 0;
    if (isr_ctx) {
        gptimer_alarm_config_t ac{};
        ac.alarm_count = static_cast<uint64_t>(delay_us) * 10U;  // timer runs at 10 MHz
        ac.flags.auto_reload_on_alarm = false;
        ESP_ERROR_CHECK(gptimer_set_raw_count(g_timer, 0));
        ESP_ERROR_CHECK(gptimer_set_alarm_action(g_timer, &ac));
        if (g_via_pin) {
            gpio_intr_enable(TRIGGER_PIN);
        }
        beginStream(false);
        g_abort_target_us = g_t0_us + delay_us;
        ESP_ERROR_CHECK(gptimer_start(g_timer));
    } else {
        beginStream(false);
        const int64_t target = g_t0_us + delay_us;
        g_abort_target_us = target;
        while (esp_timer_get_time() < target - 2000) {
            vTaskDelay(1);
        }
        portENTER_CRITICAL(&g_lock);
        while (esp_timer_get_time() < target) {
        }
        abortNow(mode);
        portEXIT_CRITICAL(&g_lock);
    }
    const int64_t t_limit = esp_timer_get_time() + 1000000;
    while (!g_abort_done && esp_timer_get_time() < t_limit) {
        vTaskDelay(1);
    }
    if (isr_ctx) {
        gptimer_stop(g_timer);
    }
    if (g_via_pin) {
        gpio_intr_disable(TRIGGER_PIN);
    }
    esp_rom_delay_us(MARK_ABORT_US);
    markerLow();

    char lv1[12];
    char lv2[12];
    levels(lv1);
    vTaskDelay(pdMS_TO_TICKS(20));
    levels(lv2);
    int counts[AXES] = {};
    readPcnt(counts);
    const StopSnap s = g_snap;

    // Part C: the descriptor the DMA was on, in absolute terms, and the bounds PCNT puts on the
    // byte the pins had reached.
    const int64_t cur = absDescriptor(s.dscr_addr, 0x3FFFFU, s.consumed);
    const int64_t pre = absDescriptor(s.dscr, 0xFFFFFFFFU, s.consumed);
    const int64_t bf0 = absDescriptor(s.dscr_bf0, 0xFFFFFFFFU, s.consumed);
    const int64_t eof = absDescriptor(s.eof_addr, 0xFFFFFFFFU, s.consumed);
    rd = RepData{};
    rd.valid = cur >= 0;
    rd.bmin = cur * static_cast<int64_t>(DESC_BYTES);
    rd.fifo = s.fifo_l1 + s.fifo_l2 + s.fifo_l3;
    rd.irq_ticks = s.irq_ticks;
    rd.step_high = s.step_high;
    rd.stop_cycles = s.t_ret - s.t_req;
    for (int a = 0; a < AXES; ++a) {
        rd.axis[a] = g_axis[a];
        rd.ring_bmin[a] = ringCountBefore(a, rd.bmin);
    }
    int64_t plo = 0;
    int64_t phi = INT64_MAX;
    for (int a = 0; a < AXES; ++a) {
        rd.counts[a] = counts[a];
        const uint32_t c = static_cast<uint32_t>(counts[a]);
        const int64_t e_c = edgeTick(a, c);
        const int64_t e_n = edgeTick(a, c + 1U);
        if (c >= 1 && e_c + 1 > plo) {
            plo = e_c + 1;
        }
        if (e_n < phi) {
            phi = e_n;
        }
    }
    rd.plo = plo;
    rd.phi = phi;

    std::printf("B %s %uk %s rep %02d: request to stop %.2f us", isr_ctx ? "isr " : "task",
                static_cast<unsigned>(rate / 1000U), MODE_NAME[mode], rep,
                static_cast<double>(rd.stop_cycles) / CPU_MHZ);
    if (isr_ctx) {
        std::printf(", alarm to callback %.1f us", static_cast<double>(s.irq_ticks) / 10.0);
    }
    if (g_via_pin) {
        std::printf(", trigger edge to abort start %.2f us, trigger edge to stopped %.2f us",
                    static_cast<double>(s.t_req - s.t_trig) / CPU_MHZ, static_cast<double>(s.t_ret - s.t_trig) / CPU_MHZ);
    }
#if EXP4_FLASH
    // Flash operation running at the abort, and how long after its planned time the abort began.
    std::printf(", flash op %s, %lld us after the planned time", s.flash_busy ? "RUNNING" : "idle",
                static_cast<long long>(s.t_us - g_abort_target_us));
#endif
    std::printf("\n  STEP pads high when forced low %u%u%u%s; pads +3 ms %s, +23 ms %s; PCNT %d/%d/%d;"
                " DIR pattern %02X\n",
                static_cast<unsigned>((s.step_high >> 15U) & 1U), static_cast<unsigned>((s.step_high >> 6U) & 1U),
                static_cast<unsigned>((s.step_high >> 4U) & 1U),
                s.step_high != 0 ? " (pulse cut short)" : "", lv1, lv2, counts[0], counts[1], counts[2],
                static_cast<unsigned>(dir >> 3U));
    std::printf("  registers: dscr %lld (+prefetch %lld, bf0 %lld, eof %lld) in descriptors of %u B;"
                " GDMA FIFO L1/L2/L3 %" PRIu32 "/%" PRIu32 "/%" PRIu32 " B; EOFs seen %" PRIu32
                "; park %" PRIu32 "\n",
                static_cast<long long>(cur), static_cast<long long>(pre), static_cast<long long>(bf0),
                static_cast<long long>(eof), static_cast<unsigned>(DESC_BYTES), s.fifo_l1, s.fifo_l2,
                s.fifo_l3, s.consumed, s.fsm_park);
    std::fflush(stdout);
}

void runPartB(int group_index, bool isr_ctx, uint32_t rate, uint32_t mode)
{
    constexpr int REPS = EXP4_B_REPS;
    static RepData reps[REPS];
    markGroup(3 + group_index);
    std::printf("\n-- group %d: abort from %s at %u steps/s, stop order %s, %d reps --\n",
                3 + group_index, isr_ctx ? (g_via_pin ? "the X_MIN pin interrupt" : "a GPTimer interrupt") : "a task",
                static_cast<unsigned>(rate), MODE_NAME[mode], REPS);
    GroupStat& gs = g_stats[g_n_stats++];
    gs = GroupStat{};
    gs.ctx = isr_ctx ? "isr" : "task";
    gs.rate = rate;
    gs.mode = mode;
    gs.stop_min_x100 = UINT32_MAX;
    int restart_ok = 0;
    for (int i = 0; i < REPS; ++i) {
        runAbortRep(isr_ctx, rate, mode, i, reps[i]);
        const RepData& rd = reps[i];
        const uint32_t x100 = static_cast<uint32_t>(static_cast<uint64_t>(rd.stop_cycles) * 100U / CPU_MHZ);
        gs.stop_min_x100 = x100 < gs.stop_min_x100 ? x100 : gs.stop_min_x100;
        gs.stop_max_x100 = x100 > gs.stop_max_x100 ? x100 : gs.stop_max_x100;
        gs.stop_sum_x100 += x100;
        gs.irq_max_ticks = rd.irq_ticks > gs.irq_max_ticks ? rd.irq_ticks : gs.irq_max_ticks;
        gs.cut_pulses += rd.step_high != 0 ? 1U : 0U;
        ++gs.reps;
        restart_ok += restartAndVerify(rate, DIR_PATTERN[(i + 1) & 1], "after e-stop") ? 1 : 0;
    }

    // Part C: fit one constant FIFO lag to the first half of the group and evaluate every rep.
    const int nfit = REPS / 2;
    for (int model = 0; model < 2; ++model) {
        const bool use_fifo = model == 1;
        const Fit fit = fitLag(reps, 0, nfit, use_fifo);
        (use_fifo ? gs.fit_b : gs.fit_a) = fit;
        std::printf("\n  position model %s: lag D from the first %d reps: %s, D in [%lld, %lld] bytes"
                    " (%.1f .. %.1f us), using D = %lld\n",
                    use_fifo ? "B (bytes read minus GDMA FIFO count, minus D)" : "A (bytes read minus D)",
                    nfit, fit.ok ? "one constant fits" : "NO CONSTANT FITS (the lag varies)",
                    static_cast<long long>(fit.dlo), static_cast<long long>(fit.dhi),
                    static_cast<double>(fit.dlo) / 2.0, static_cast<double>(fit.dhi) / 2.0,
                    static_cast<long long>(fit.mid));
        EvalStat all{};
        EvalStat held{};
        for (int i = 0; i < REPS; ++i) {
            if (!reps[i].valid) {
                continue;
            }
            EvalStat& st = (i >= nfit) ? held : all;
            int mid[AXES];
            int lo[AXES];
            int hi[AXES];
            evalRep(reps[i], fit.mid, use_fifo, st, mid, lo, hi);
            std::printf("  C rep %02d%s computed %d/%d/%d [%d..%d | %d..%d | %d..%d] PCNT %d/%d/%d diff %+d/%+d/%+d\n", i,
                        i >= nfit ? " (held out)" : " (fit set)", mid[0], mid[1], mid[2], lo[0], hi[0],
                        lo[1], hi[1], lo[2], hi[2], reps[i].counts[0], reps[i].counts[1], reps[i].counts[2],
                        reps[i].counts[0] - mid[0], reps[i].counts[1] - mid[1], reps[i].counts[2] - mid[2]);
        }
        (use_fifo ? gs.held_b : gs.held_a) = held;
        std::printf("  model %c, held-out reps: %" PRIu32 " axis-counts, PCNT inside the computed range %" PRIu32
                    ", computed range a single count %" PRIu32 " (PCNT equal in %" PRIu32 "), ring scan"
                    " checked %" PRIu32 " times and disagrees with the generator %" PRIu32 " times; PCNT - computed ",
                    use_fifo ? 'B' : 'A', held.n, held.in_range, held.exact_window, held.exact_equal,
                    held.ring_checked, held.ring_mismatch);
        printHist(held);
        std::printf("\n  model %c, fit set: PCNT inside the range %" PRIu32 " of %" PRIu32 " ; PCNT - computed ",
                    use_fifo ? 'B' : 'A', all.in_range, all.n);
        printHist(all);
        std::printf("\n");
    }
    std::printf("  group %d: stop time min %.2f mean %.2f max %.2f us; %" PRIu32 " of %" PRIu32
                " aborts found a STEP pad high; restarts with PCNT equal to the command %d of %" PRIu32 "\n",
                3 + group_index, gs.stop_min_x100 / 100.0, gs.stop_sum_x100 / 100.0 / gs.reps,
                gs.stop_max_x100 / 100.0, gs.cut_pulses, gs.reps, restart_ok, gs.reps);
    std::fflush(stdout);
}

// ---- Run ----------------------------------------------------------------------------------

void experimentTask(void*)
{
    std::printf("\n=== step-generation experiment 4: fail-safe, plan A %d reps x 2, B %d reps x 16 groups ===\n",
                EXP4_A_REPS, EXP4_B_REPS);
    std::printf("DRIVER_ENABLE (GPIO 8) held high: drivers disabled. No motors.\n");
    std::printf("analyser map: D0 STEP_X D1 DIR_X D2 STEP_Y D3 DIR_Y D4 STEP_Z D5 DIR_Z D6 EN D7 marker\n");
    std::printf("marker: %u us pulses = group id burst; %u us high = abort/underrun event; %u us high = restart\n",
                static_cast<unsigned>(MARK_GROUP_US), static_cast<unsigned>(MARK_ABORT_US),
                static_cast<unsigned>(MARK_RESTART_US));
    std::printf("ring %u x %u B at %u Hz, %u B descriptors, %u buffers held back from refill\n",
                static_cast<unsigned>(RING_BUFS), static_cast<unsigned>(BUF_BYTES),
                static_cast<unsigned>(STEP_CLOCK_HZ), static_cast<unsigned>(DESC_BYTES),
                static_cast<unsigned>(HOLDBACK));
    std::printf("capture starts in 10 s\n");
    std::fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(10000));

    gptimer_config_t tcfg{};
    tcfg.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    tcfg.direction = GPTIMER_COUNT_UP;
    tcfg.resolution_hz = 10000000;
    ESP_ERROR_CHECK(gptimer_new_timer(&tcfg, &g_timer));
    gptimer_event_callbacks_t tcb{};
    tcb.on_alarm = onTimer;
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(g_timer, &tcb, nullptr));
    ESP_ERROR_CHECK(gptimer_enable(g_timer));  // the interrupt is allocated on this core (0)
#if EXP4_D
    {
        gpio_config_t pin{};
        pin.pin_bit_mask = 1ULL << static_cast<uint32_t>(TRIGGER_PIN);
        pin.mode = GPIO_MODE_INPUT;
        pin.pull_down_en = GPIO_PULLDOWN_ENABLE;
        pin.intr_type = GPIO_INTR_POSEDGE;
        ESP_ERROR_CHECK(gpio_config(&pin));
        gpio_intr_disable(TRIGGER_PIN);  // enabled around each abort only
        ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_IRAM));
        ESP_ERROR_CHECK(gpio_isr_handler_add(TRIGGER_PIN, onTriggerPin, nullptr));
        g_via_pin = true;
        std::printf("\n== Part D (#32): homing trigger on GPIO %d (X_MIN) wired to the marker pad GPIO 2 ==\n", static_cast<int>(TRIGGER_PIN));
    }
#endif

#if EXP4_D
    {
        int group_d = 0;
        for (const uint32_t rate : {uint32_t{800}, uint32_t{2000}, uint32_t{4000}, R}) {  // 10, 25 and 50 mm/s at 80 steps/mm, and R
            runPartB(group_d++, true, rate, FORCE_FIRST);
        }
        std::printf("\n=== part D complete; reset the board to run again ===\n");
        std::fflush(stdout);
        for (;;) {
            vTaskDelay(pdMS_TO_TICKS(5000));
        }
    }
#endif
    std::printf("\n== Part A: underrun at %u steps/s ==\n", static_cast<unsigned>(R));
    PartAStat as[2];
    for (int g = 0; g < 2; ++g) {
        markGroup(1 + g);
        std::printf("\n-- group %d: last committed byte with STEP %s, %d reps --\n", 1 + g,
                    g == 1 ? "HIGH" : "low", EXP4_A_REPS);
        as[g] = runPartA(g == 1, EXP4_A_REPS);
    }
    for (int g = 0; g < 2; ++g) {
        std::printf("A group %d (STEP %s): %" PRIu32 " reps; descriptor error flagged %" PRIu32 "; pads low %" PRIu32
                    "; PCNT equal to handed %" PRIu32 "; replay seen %" PRIu32 "; restart ok %" PRIu32 "\n",
                    1 + g, g == 1 ? "HIGH" : "low", as[g].reps, as[g].err_flagged, as[g].pads_low,
                    as[g].pcnt_equal_handed, as[g].replay_seen, as[g].restart_ok);
    }

    std::printf("\n== Parts B and C: e-stop and position recovery ==\n");
    int group = 0;
    for (const bool isr_ctx : {false, true}) {
        for (const uint32_t rate : {R, 2U * R}) {
            for (uint32_t mode = 0; mode < 4; ++mode) {
                runPartB(group++, isr_ctx, rate, mode);
            }
        }
    }

    std::printf("\n== summary of parts B and C (request to stop in us; position model B = GDMA FIFO counted) ==\n");
    for (int g = 0; g < g_n_stats; ++g) {
        const GroupStat& s = g_stats[g];
        std::printf("group %2d %-4s %5u/s %-11s stop min %6.2f mean %6.2f max %6.2f; cut pulses %2" PRIu32 "/%" PRIu32
                    "; lag A %s [%lld,%lld] B %s [%lld,%lld]; held out in range A %" PRIu32 "/%" PRIu32 " B %" PRIu32
                    "/%" PRIu32 ", exact A %" PRIu32 " B %" PRIu32 "\n",
                    3 + g, s.ctx, static_cast<unsigned>(s.rate), MODE_NAME[s.mode], s.stop_min_x100 / 100.0,
                    s.stop_sum_x100 / 100.0 / s.reps, s.stop_max_x100 / 100.0, s.cut_pulses, s.reps,
                    s.fit_a.ok ? "const" : "NONE ", static_cast<long long>(s.fit_a.dlo),
                    static_cast<long long>(s.fit_a.dhi), s.fit_b.ok ? "const" : "NONE ",
                    static_cast<long long>(s.fit_b.dlo), static_cast<long long>(s.fit_b.dhi),
                    s.held_a.in_range, s.held_a.n, s.held_b.in_range, s.held_b.n, s.held_a.exact_window,
                    s.held_b.exact_window);
    }
    std::printf("\n=== experiment 4 complete; reset the board to run again ===\n");
    std::fflush(stdout);
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        std::printf("[idle]\n");
        std::fflush(stdout);
    }
}

}  // namespace

#if EXP4_FLASH
/// Raw erases and writes on the scratch partition, forever, on core 0: a 64 KB block erase, then
/// a 4 KB sector erase, each followed by a 256 B write. Only the scratch partition is touched.
void flashLoadTask(void*)
{
    const esp_partition_t* scratch = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, static_cast<esp_partition_subtype_t>(0x99), "scratch");
    static uint8_t page[256] = {};
    for (std::size_t i = 0; i < sizeof(page); ++i) {
        page[i] = static_cast<uint8_t>(i * 7U + 1U);
    }
    if (scratch == nullptr) {
        std::printf("scratch partition NOT FOUND: no flash load (use a partitions_exp6.csv environment)\n");
        vTaskDelete(nullptr);
    }
    uint32_t it = 0;
    for (;;) {
        const bool block = (it & 1U) == 0U;
        const uint32_t unit = block ? 0x10000U : 0x1000U;
        const uint32_t off = ((it >> 1U) % (scratch->size / 0x10000U)) * 0x10000U;
        g_flash_busy = true;
        esp_partition_erase_range(scratch, off, unit);
        esp_partition_write(scratch, off, page, sizeof(page));
        g_flash_busy = false;
        ++it;
        vTaskDelay(1);
    }
}
#endif

extern "C" void app_main()
{
    // Drivers disabled before anything else, and never driven low.
    gpio_config_t cfg{};
    cfg.pin_bit_mask = (1ULL << static_cast<uint32_t>(DRIVER_ENABLE)) | (1ULL << static_cast<uint32_t>(MARKER));
    cfg.mode = GPIO_MODE_OUTPUT;
    gpio_config(&cfg);
    gpio_set_level(DRIVER_ENABLE, 1);
    gpio_set_level(MARKER, 0);

#if EXP4_FLASH
    xTaskCreatePinnedToCore(flashLoadTask, "flashload", 4096, nullptr, 6, nullptr, 0);
#endif
    xTaskCreatePinnedToCore(setupStreamCore1, "setup1", 4096, xTaskGetCurrentTaskHandle(), 5, nullptr, 1);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    xTaskCreatePinnedToCore(experimentTask, "exp4", 12288, nullptr, 10, nullptr, 0);
}
