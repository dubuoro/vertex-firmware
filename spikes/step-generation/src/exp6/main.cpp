// Step-generation spike, experiment 6 (issue #12): flash writes during motion. Throwaway.
//
// Non-negotiable 2 forbids internal flash writes while the machine moves. This experiment does
// not change the rule; it measures what a write costs so the rule rests on a number. Three axes
// stream from the ring of experiment 3 (64 x 1 KB at 2 MHz, 32.8 ms of lookahead) while core 0
// runs flash operations. No motors: DRIVER_ENABLE (GPIO 8) is driven high first and never low.
// Pins: docs/architecture/hardware.md. Nothing is disabled beyond the idle-watchdog setting
// already in sdkconfig.defaults. No WiFi, no credentials.
//
// Fill path (compile-time, one environment each):
//   interrupt  the GDMA end-of-frame interrupt on core 1 fills the ring with integer maths,
//              entirely from IRAM (as experiment 3).
//   task       the interrupt only wakes a task on core 1 that fills with float maths (-DFILL_TASK=1).
//              A flash operation stops every task on core 1 for its whole cache-disabled window,
//              so the ring has to outlast the window: the longest wait from the interrupt to the
//              start of the refill is the number to compare with the 32.8 ms of lookahead.
//
// Phases of EXP6_PHASE_S seconds (default 20), a baseline first:
//   0 baseline: no flash activity
//   1 NVS: set a 1500 B blob and commit, in a loop (as experiment 3)
//   2 raw sectors: erase one 4 KB sector of the scratch partition, write 256 B, write 3840 B
//   3 raw blocks: erase one 64 KB block (esp_flash_erase_region takes the chip's block-erase
//              command when the range is 64 KB aligned and CONFIG_SPI_FLASH_BYPASS_BLOCK_ERASE
//              is off), then the same two writes
//   4 raw sectors at 80,000 steps/s
// The raw operations touch only the `scratch` data partition (partitions_exp6.csv). Each
// flash operation is bracketed by the marker (GPIO 2) high for its whole duration, and a phase
// starts with a burst of N short marker pulses (N = phase number + 1), so tools/analyze_exp6.py
// can line up STEP gaps with the operations.
//
// CAN (-DEXP6_CAN=1): the exp3 chain (self-test + loopback, GPIO 14 TX / 21 RX, with the
// jumper between them as on the bench, frames chained from on_tx_done) runs through every
// phase. Per phase: frames, failed, bus-off events, bus errors and the longest gap between
// two transmit-done callbacks. With the IRAM-safe TWAI options (exp6.defaults is combined with
// exp6_twai_iram.defaults and exp6_rtos_iram.defaults, see README) the callbacks are placed
// in IRAM and must not touch flash.
//
// Assumptions this run confirms or refutes:
//  1. esp_flash_erase_region() issues a block-erase command for a 64 KB aligned range on this
//     chip: the "block erase" duration is several times the "sector erase" one.
//  2. A flash operation stalls every task on core 1 but not a cache-safe interrupt there: the
//     core-1 ticker lateness is about the operation length while the ISR gap stays ~512 us.
//  3. CONFIG_FREERTOS_IN_IRAM is enough for the interrupt-to-task wake-up on core 1 to run with
//     the cache off. If the task environments panic with "Cache disabled but cached memory
//     region accessed", something else the wake-up path calls still lives in flash.

#include <sdkconfig.h>

#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include <driver/gpio.h>
#include <driver/pulse_cnt.h>
#include <esp_attr.h>
#include <esp_cpu.h>
#include <esp_flash.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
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
#include <nvs.h>
#include <nvs_flash.h>
#include <soc/gpio_reg.h>
#include <soc/lcd_cam_struct.h>
#include <soc/soc.h>

#ifndef FILL_TASK
#define FILL_TASK 0
#endif
#ifndef EXP6_CAN
#define EXP6_CAN 0
#endif
// CAN wiring and mode (#17): 0 jumper from GPIO 14 to 21, self-test and loopback (as before);
// 1 the SN65HVD230 on GPIO 14 / 21 with no jumper, self-test (no ACK needed), no loopback;
// 2 the same, normal mode: with no other node on the bus nothing ACKs the frames.
#ifndef EXP6_CAN_MODE
#define EXP6_CAN_MODE 0
#endif
#ifndef EXP6_PHASE_S
#define EXP6_PHASE_S 20
#endif

#if EXP6_CAN
#include <esp_twai.h>
#include <esp_twai_onchip.h>
#endif

namespace
{

constexpr int AXES = 3;
constexpr gpio_num_t STEP_PINS[AXES] = {GPIO_NUM_15, GPIO_NUM_6, GPIO_NUM_4};
constexpr gpio_num_t DIR_PINS[AXES] = {GPIO_NUM_16, GPIO_NUM_7, GPIO_NUM_5};
constexpr gpio_num_t DRIVER_ENABLE = GPIO_NUM_8;
constexpr gpio_num_t MARKER = GPIO_NUM_2;
constexpr uint32_t MARKER_GPIO_MASK = 1U << 2U;
#if EXP6_CAN
constexpr gpio_num_t CAN_TX = GPIO_NUM_14;
constexpr gpio_num_t CAN_RX = GPIO_NUM_21;
#endif

constexpr uint8_t DIR_BITS = (1U << 3U) | (1U << 5U);  // X and Z high, as in the other experiments

constexpr uint32_t STEP_CLOCK_HZ = 2000000;
constexpr uint32_t PULSE_TICKS = 4;  // 2 us
constexpr std::size_t BUF_BYTES = 1024;
constexpr std::size_t RING_BUFS = 64;
constexpr uint32_t CPU_MHZ = 240;
constexpr uint32_t LCD_SOURCE_HZ = 160000000;
constexpr uint32_t R = 40000;  // design rate, steps/s per axis

constexpr uint32_t SCRATCH_SUBTYPE = 0x99;  // custom data subtype of the scratch partition
constexpr uint32_t SECTOR = 4096;
constexpr uint32_t BLOCK = 65536;

enum FlashMode : uint8_t
{
    F_NONE = 0,
    F_NVS = 1,
    F_SECTOR = 2,
    F_BLOCK = 3,
};

struct Phase
{
    const char* name;
    uint32_t speed;    // steps/s on every axis
    uint32_t seconds;
    uint8_t flash;
};

constexpr Phase PHASES[] = {
    {"baseline, no flash activity", R, EXP6_PHASE_S, F_NONE},
    {"NVS commits", R, EXP6_PHASE_S, F_NVS},
    {"raw sector erase + writes", R, EXP6_PHASE_S, F_SECTOR},
    {"raw 64 KB block erase + writes", R, EXP6_PHASE_S, F_BLOCK},
    {"raw sector erase + writes at 2R", 2 * R, EXP6_PHASE_S, F_SECTOR},
};

// ---- Shared state -------------------------------------------------------------------------

dma_descriptor_t* g_desc = nullptr;
uint8_t* g_ring = nullptr;
gdma_channel_handle_t g_dma = nullptr;
pcnt_unit_handle_t g_pcnt[AXES] = {};

volatile uint32_t g_consumed = 0;
volatile uint32_t g_errors = 0;
volatile uint32_t g_late = 0;
volatile uint32_t g_min_owned = 0;
volatile uint32_t g_min_owned_busy = 0;  // lookahead floor while a flash operation was running
volatile uint32_t g_dt_max = 0;          // longest gap between two end-of-frame interrupts, cycles
volatile uint32_t g_dt_min = 0;
volatile uint32_t g_dt_max_busy = 0;
volatile uint32_t g_isr_max = 0;
volatile uint64_t g_isr_cycles = 0;
volatile uint64_t g_isr_cycles_at_end = 0;
volatile int64_t g_t_first_us = 0;
volatile int64_t g_t_end_us = 0;
volatile int64_t g_t_err_us = 0;
volatile uint32_t g_active_eofs = 0;
volatile uint32_t g_entry_cycle = 0;
volatile uint32_t g_wake_max = 0;  // task fill: longest wait from interrupt to refill start
volatile uint32_t g_wake_max_busy = 0;
// Task fill: longest time between two refill starts. g_wake_max is measured from the last
// interrupt, which stops once the DMA hits a descriptor error, so it under-reports a stall of
// the task by up to the lookahead (#64). This one is the stall itself.
volatile uint32_t g_refill_last = 0;
volatile uint32_t g_refill_gap_max = 0;
volatile uint32_t g_post_error_refills = 0;  // refills run after the first descriptor error
#if FILL_TASK
TaskHandle_t g_filler = nullptr;
#endif
volatile uint32_t g_last_entry = 0;
uint64_t g_next_abs = 0;

volatile bool g_flash_busy = false;  // a flash operation is in progress (set by the flash task)
volatile uint8_t g_flash_mode = F_NONE;
// End-of-phase handshake with the flash task (#62, checked in tools/test_flash_handshake.py):
// the task counts its loop iterations before it reads the mode.
volatile uint32_t g_flash_loops = 0;
volatile uint32_t g_flash_active_iters = 0;  // iterations that ran a flash operation
volatile uint32_t g_tick_gap_max = 0;  // core-1 ticker: longest interval between two runs, cycles

struct Axis
{
    uint32_t v;
    uint32_t n_total;
    uint32_t k;
    uint64_t next_tick;
    uint32_t carry;
    uint32_t q;
    uint32_t r;
    uint32_t rem;
    uint64_t cum;
    uint64_t base;
    uint32_t seg;    // float variant: whole seconds of steps so far
    uint32_t jj;     // float variant: step index inside the second
    float tick_f;    // float variant: ticks per step
};
Axis g_axis[AXES] = {};
uint64_t g_end_tick = 0;

struct OpStat
{
    volatile uint32_t n;
    volatile uint32_t min_us;
    volatile uint32_t max_us;
    volatile uint64_t sum_us;
};
enum OpKind
{
    OP_NVS = 0,
    OP_SECTOR,
    OP_BLOCK,
    OP_W256,
    OP_W3840,
    OP_KINDS,
};
const char* const OP_NAME[OP_KINDS] = {"NVS set+commit", "sector erase 4 KB", "block erase 64 KB",
                                       "write 256 B", "write 3840 B"};
OpStat g_op[OP_KINDS] = {};
volatile uint32_t g_flash_errors = 0;

inline __attribute__((always_inline)) void markerHigh()
{
    REG_WRITE(GPIO_OUT_W1TS_REG, MARKER_GPIO_MASK);
}

inline __attribute__((always_inline)) void markerLow()
{
    REG_WRITE(GPIO_OUT_W1TC_REG, MARKER_GPIO_MASK);
}

#if EXP6_CAN
twai_frame_t g_can_frame{};
volatile bool g_can_chain_active = false;
volatile uint32_t g_can_frames = 0;
volatile uint32_t g_can_failures = 0;
volatile uint32_t g_can_busoff = 0;
volatile uint32_t g_can_errors = 0;
volatile uint32_t g_can_gap_max = 0;  // cycles between two transmit-done callbacks, this phase
volatile uint32_t g_can_last_cb = 0;
twai_node_handle_t g_can_node = nullptr;  // for the state and error counters in the report
#endif

// ---- Fill path: IRAM and internal RAM only ------------------------------------------------

#if FILL_TASK
uint32_t IRAM_ATTR roundTicks(float x)
{
    // 32-bit conversion: a 64-bit one is a libgcc call that may live in flash.
    return static_cast<uint32_t>(x + 0.5F);
}
#endif

/// Advances one axis to its next step. Interrupt variant: integer, exact over any length.
/// Task variant: float on a second-relative step index with an integer tick base, the shape
/// the real solver is expected to have (no division, no 64-bit float conversion).
void IRAM_ATTR advance(Axis& ax)
{
    ++ax.k;
    if (ax.k > ax.n_total) {
        ax.next_tick = UINT64_MAX;
        return;
    }
#if FILL_TASK
    ax.next_tick = ax.base + static_cast<uint64_t>(ax.seg) * STEP_CLOCK_HZ +
                   roundTicks(static_cast<float>(ax.jj) * ax.tick_f);
    if (++ax.jj >= ax.v) {
        ax.jj = 0;
        ++ax.seg;
    }
#else
    ax.cum += ax.q;
    ax.rem += ax.r;
    if (ax.rem >= ax.v) {
        ax.rem -= ax.v;
        ++ax.cum;
    }
    ax.next_tick = ax.base + ax.cum;
#endif
}

void IRAM_ATTR fillBuffer(uint64_t abs_index, uint8_t* buf)
{
    const uint64_t b0 = abs_index * BUF_BYTES;
    const uint64_t b1 = b0 + BUF_BYTES;
    uint32_t* w = reinterpret_cast<uint32_t*>(buf);
    const uint32_t pattern = DIR_BITS * 0x01010101U;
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
    const bool busy = g_flash_busy;
    if (g_last_entry != 0) {
        const uint32_t dt = t0 - g_last_entry;
        if (dt > g_dt_max) {
            g_dt_max = dt;
        }
        if (dt < g_dt_min) {
            g_dt_min = dt;
        }
        if (busy && dt > g_dt_max_busy) {
            g_dt_max_busy = dt;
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
    if (busy && owned < g_min_owned_busy) {
        g_min_owned_busy = owned;
    }
#if FILL_TASK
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
        // After the first descriptor error the DMA has stopped and no interrupt wakes this task
        // any more, so only the first refill after the error, which ends the stall that caused
        // it, is counted. A later wake-up is not a stall of the task (#64, #62).
        const bool counted = g_errors == 0 || g_post_error_refills == 0;
        if (g_errors != 0) {
            g_post_error_refills = g_post_error_refills + 1U;
        }
        const uint32_t wake = t0 - g_entry_cycle;
        if (counted && wake > g_wake_max) {
            g_wake_max = wake;
        }
        if (counted && g_flash_busy && wake > g_wake_max_busy) {
            g_wake_max_busy = wake;
        }
        if (counted && g_refill_last != 0 && t0 - g_refill_last > g_refill_gap_max) {
            g_refill_gap_max = t0 - g_refill_last;
        }
        g_refill_last = t0;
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
    if (g_errors == 0) {
        g_t_err_us = esp_timer_get_time();
    }
    g_errors = g_errors + 1U;
    return false;
}

// ---- Setup of the generator for one phase -------------------------------------------------

void setupAxes(const Phase& ph)
{
    static const uint32_t OFFSET_TICKS[AXES] = {0, 3, 7};  // the three lanes are never in step
    const uint64_t start = STEP_CLOCK_HZ / 50;             // 20 ms of idle first
    for (int a = 0; a < AXES; ++a) {
        Axis& ax = g_axis[a];
        ax.v = ph.speed;
        ax.n_total = ph.speed * ph.seconds;
        ax.carry = 0;
        ax.k = 0;
        ax.q = STEP_CLOCK_HZ / ax.v;
        ax.r = STEP_CLOCK_HZ % ax.v;
        ax.rem = ax.v / 2;
        ax.cum = 0;
        ax.seg = 0;
        ax.jj = 0;
        ax.tick_f = static_cast<float>(STEP_CLOCK_HZ) / static_cast<float>(ax.v);
        ax.base = start + OFFSET_TICKS[a];
#if FILL_TASK
        advance(ax);  // first step: jj is 0, so it lands at the base
#else
        // The integer advance() adds q before it sets next_tick, so calling it from k = 0 would
        // put step 1 one period after the base, unlike the float variant (#62, as exp4). Step 1
        // is at the base; advance() continues from cum 0 and rem v / 2 at j = 1.
        ax.k = 1;
        ax.next_tick = ax.base;
#endif
    }
    g_end_tick = start + static_cast<uint64_t>(STEP_CLOCK_HZ) * ph.seconds;
}

// ---- Flash load on core 0 -----------------------------------------------------------------

/// Brackets one flash operation: marker high, `busy` set for the fill path's statistics, and
/// the duration recorded. Constructed on the stack around exactly one call. The duration goes
/// into the statistics only when the caller sets `ok`: a call that failed returns fast and
/// would pull min and mean down (#62); failures are counted in g_flash_errors instead.
struct OpTimer
{
    OpStat& st;
    int64_t t0;
    bool ok;
    explicit OpTimer(OpStat& s) : st(s), t0(0), ok(false)
    {
        g_flash_busy = true;
        markerHigh();
        t0 = esp_timer_get_time();
    }
    ~OpTimer()
    {
        const int64_t t1 = esp_timer_get_time();
        markerLow();
        g_flash_busy = false;
        if (!ok) {
            return;
        }
        const uint32_t us = static_cast<uint32_t>(t1 - t0);
        st.n = st.n + 1U;
        st.sum_us = st.sum_us + us;
        if (st.n == 1 || us < st.min_us) {
            st.min_us = us;
        }
        if (us > st.max_us) {
            st.max_us = us;
        }
    }
};

void flashTask(void*)
{
    nvs_handle_t h = 0;
    const bool nvs_ok = nvs_open("spike", NVS_READWRITE, &h) == ESP_OK;  // fails if init failed
    static uint8_t blob[1500] = {};  // big enough that pages fill and sectors are erased often
    static uint8_t page[SECTOR] = {};
    for (std::size_t i = 0; i < sizeof(page); ++i) {
        page[i] = static_cast<uint8_t>(i * 7U + 1U);
    }
    const esp_partition_t* scratch = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, static_cast<esp_partition_subtype_t>(SCRATCH_SUBTYPE), "scratch");
    uint32_t n = 0;
    uint32_t it = 0;
    for (;;) {
        g_flash_loops = g_flash_loops + 1U;  // before the read: see runPhase()
        const uint8_t mode = g_flash_mode;
        if (mode == F_NONE || (mode != F_NVS && scratch == nullptr) || (mode == F_NVS && !nvs_ok)) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        g_flash_active_iters = g_flash_active_iters + 1U;
        if (mode == F_NVS) {
            blob[0] = static_cast<uint8_t>(n++);
            esp_err_t err;
            {
                OpTimer t(g_op[OP_NVS]);
                err = nvs_set_blob(h, "k", blob, sizeof(blob));
                if (err == ESP_OK) {
                    err = nvs_commit(h);
                }
                t.ok = err == ESP_OK;
            }
            if (err != ESP_OK) {
                g_flash_errors = g_flash_errors + 1U;
            }
        } else {
            const bool block = mode == F_BLOCK;
            const uint32_t unit = block ? BLOCK : SECTOR;
            const uint32_t slots = scratch->size / unit;
            const uint32_t off = (it++ % slots) * unit;
            esp_err_t err;
            {
                OpTimer t(g_op[block ? OP_BLOCK : OP_SECTOR]);
                err = esp_partition_erase_range(scratch, off, unit);
                t.ok = err == ESP_OK;
            }
            if (err == ESP_OK) {
                OpTimer t(g_op[OP_W256]);
                err = esp_partition_write(scratch, off, page, 256);
                t.ok = err == ESP_OK;
            }
            if (err == ESP_OK) {
                OpTimer t(g_op[OP_W3840]);
                err = esp_partition_write(scratch, off + 256, page + 256, SECTOR - 256);
                t.ok = err == ESP_OK;
            }
            if (err != ESP_OK) {
                g_flash_errors = g_flash_errors + 1U;
            }
        }
        vTaskDelay(1);
    }
}

/// Core 1 sees a flash operation as a window in which no task runs. A task that asks for a
/// 1 ms tick shows how long that window was (the cache-safe interrupt is not affected).
void IRAM_ATTR tickerTask(void*)
{
    uint32_t last = esp_cpu_get_cycle_count();
    for (;;) {
        vTaskDelay(1);
        const uint32_t now = esp_cpu_get_cycle_count();
        const uint32_t gap = now - last;
        last = now;
        if (gap > g_tick_gap_max) {
            g_tick_gap_max = gap;
        }
    }
}

#if EXP6_CAN
bool IRAM_ATTR onCanTxDone(twai_node_handle_t node, const twai_tx_done_event_data_t* ev, void*)
{
    const uint32_t now = esp_cpu_get_cycle_count();
    if (g_can_last_cb != 0) {
        const uint32_t gap = now - g_can_last_cb;
        if (gap > g_can_gap_max) {
            g_can_gap_max = gap;
        }
    }
    g_can_last_cb = now;
    if (ev->is_tx_success) {
        g_can_frames = g_can_frames + 1U;
    } else {
        g_can_failures = g_can_failures + 1U;
    }
    if (twai_node_transmit(node, &g_can_frame, 0) == ESP_OK) {
        return false;
    }
    g_can_chain_active = false;
    return false;
}

bool IRAM_ATTR onCanState(twai_node_handle_t, const twai_state_change_event_data_t* ev, void*)
{
    if (ev->new_sta == TWAI_ERROR_BUS_OFF) {
        g_can_busoff = g_can_busoff + 1U;
    }
    return false;
}

bool IRAM_ATTR onCanError(twai_node_handle_t, const twai_error_event_data_t*, void*)
{
    g_can_errors = g_can_errors + 1U;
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
    cfg.flags.enable_self_test = EXP6_CAN_MODE != 2;
    cfg.flags.enable_loopback = EXP6_CAN_MODE == 0;  // as experiment 3 only with the jumper
    twai_node_handle_t node = nullptr;
    ESP_ERROR_CHECK(twai_new_node_onchip(&cfg, &node));
    g_can_node = node;
    static uint8_t data[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    g_can_frame.header.id = 0x555;
    g_can_frame.header.dlc = 8;
    g_can_frame.buffer = data;
    g_can_frame.buffer_len = 8;
    twai_event_callbacks_t cbs{};
    cbs.on_tx_done = onCanTxDone;
    cbs.on_state_change = onCanState;
    cbs.on_error = onCanError;
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(node, &cbs, nullptr));
    ESP_ERROR_CHECK(twai_node_enable(node));
    for (;;) {
        if (g_can_chain_active) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        g_can_chain_active = true;  // the callback keeps it going
        if (twai_node_transmit(node, &g_can_frame, 20) != ESP_OK) {
            g_can_chain_active = false;
            g_can_failures = g_can_failures + 1U;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}
#endif  // EXP6_CAN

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
    xTaskCreatePinnedToCore(fillerTask, "filler", 4096, nullptr, configMAX_PRIORITIES - 1, &g_filler,
                            1);
#endif
    gdma_channel_alloc_config_t alloc{};
    // Without this the interrupt is not in the cache-safe region and a flash operation on core 0
    // blocked it for up to 25.7 ms (first NVS run of experiment 3).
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

// ---- One phase ----------------------------------------------------------------------------

void markPhase(int id)
{
    for (int i = 0; i < id; ++i) {
        markerHigh();
        esp_rom_delay_us(20);
        markerLow();
        esp_rom_delay_us(20);
    }
}

void printOps()
{
    for (int k = 0; k < OP_KINDS; ++k) {
        const OpStat& s = g_op[k];
        if (s.n == 0) {
            continue;
        }
        std::printf("    %-18s n %6" PRIu32 "  min %8.2f  mean %8.2f  max %8.2f ms\n", OP_NAME[k], s.n,
                    s.min_us / 1000.0, static_cast<double>(s.sum_us) / s.n / 1000.0, s.max_us / 1000.0);
    }
}

#if EXP6_CAN
struct CanMark
{
    uint32_t frames;
    uint32_t failures;
    uint32_t busoff;
    uint32_t errors;
};
CanMark g_can_mark = {};
#endif

void runPhase(int index, const Phase& ph)
{
    for (OpStat& s : g_op) {
        s.n = 0;
        s.min_us = 0;
        s.max_us = 0;
        s.sum_us = 0;
    }
    g_flash_errors = 0;
    markPhase(index + 1);  // N short marker pulses: phase number + 1 (the analyser's phase id)
    g_flash_mode = ph.flash;
    vTaskDelay(pdMS_TO_TICKS(1000));  // let the flash load reach steady state

    configureLcd();
    setupAxes(ph);
    linkRing();
    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_clear_count(g_pcnt[a]);
    }
    g_consumed = 0;
    g_errors = 0;
    g_late = 0;
    g_min_owned = RING_BUFS;
    g_min_owned_busy = RING_BUFS;
    g_dt_max = 0;
    g_dt_max_busy = 0;
    g_dt_min = UINT32_MAX;
    g_isr_max = 0;
    g_isr_cycles = 0;
    g_isr_cycles_at_end = 0;
    g_wake_max = 0;
    g_wake_max_busy = 0;
    g_refill_last = 0;
    g_refill_gap_max = 0;
    g_post_error_refills = 0;
    g_tick_gap_max = 0;
    g_t_first_us = 0;
    g_t_end_us = 0;
    g_t_err_us = 0;
    g_active_eofs = static_cast<uint32_t>(g_end_tick / BUF_BYTES);
    g_last_entry = 0;
    g_next_abs = 0;
#if EXP6_CAN
    g_can_gap_max = 0;
    g_can_mark = {g_can_frames, g_can_failures, g_can_busoff, g_can_errors};
#endif
    refill();  // prime the whole ring; the interrupt is not running yet

    gdma_reset(g_dma);
    ESP_ERROR_CHECK(gdma_start(g_dma, reinterpret_cast<intptr_t>(&g_desc[0])));
    const int64_t t0 = esp_timer_get_time();
    lcd_ll_start(&LCD_CAM);

    const uint64_t stop_after = (g_end_tick + STEP_CLOCK_HZ / 50) / BUF_BYTES + 2;
    const int64_t deadline = t0 + (static_cast<int64_t>(g_end_tick) * 1000000 / STEP_CLOCK_HZ) + 10000000;
    int64_t next_beat = t0 + 10000000;
    while (g_consumed < stop_after && g_errors == 0 && esp_timer_get_time() < deadline) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (esp_timer_get_time() >= next_beat) {
            next_beat += 10000000;
            std::printf("  [%5.0f s] EOF %" PRIu32 " err %" PRIu32 " late %" PRIu32 " min_owned %" PRIu32
                        " flash ops %" PRIu32 "\n",
                        static_cast<double>(esp_timer_get_time() - t0) / 1e6, g_consumed, g_errors, g_late,
                        g_min_owned, g_op[OP_NVS].n + g_op[OP_SECTOR].n + g_op[OP_BLOCK].n);
            std::fflush(stdout);
        }
    }
    const int64_t t1 = esp_timer_get_time();
    lcd_ll_stop(&LCD_CAM);
    gdma_stop(g_dma);
#if EXP6_CAN
    // Taken at the stop, before the wait for the flash task below: an operation still running
    // after the stepping ended is not part of the phase (#62).
    const uint32_t can_open_gap = esp_cpu_get_cycle_count() - g_can_last_cb;
    const uint32_t can_gap_max = g_can_gap_max;
    const uint32_t can_frames = g_can_frames;
    const uint32_t can_failures = g_can_failures;
    const uint32_t can_busoff = g_can_busoff;
    const uint32_t can_errors = g_can_errors;
    twai_node_status_t can_status{};
    twai_node_record_t can_record{};
    const bool can_info_ok = twai_node_get_info(g_can_node, &can_status, &can_record) == ESP_OK;
#endif
    // Write NONE, then wait until the flash task has begun one more loop iteration: that
    // iteration reads the mode after the write, and it begins only after the previous one, with
    // its operation, has finished. An idle flag cannot do this: it can be stale-true, and the
    // task can hold a mode it read before the write (#62; the interleavings are enumerated in
    // tools/test_flash_handshake.py).
    g_flash_mode = F_NONE;
    const uint32_t loops_at_write = g_flash_loops;
    int idle_wait = 0;
    while (idle_wait < 600 && g_flash_loops < loops_at_write + 1U) {  // an operation in flight may take 100s of ms
        vTaskDelay(pdMS_TO_TICKS(10));
        ++idle_wait;
    }
    const bool flash_settled = g_flash_loops >= loops_at_write + 1U;
    // Held here, and not after the report as before, so a flash operation that starts after the
    // wait is seen: the count of active iterations must not move.
    const uint32_t active_at_settle = g_flash_active_iters;
    vTaskDelay(pdMS_TO_TICKS(1500));
    const uint32_t late_ops = g_flash_active_iters - active_at_settle;

    int counts[AXES] = {};
    for (int a = 0; a < AXES; ++a) {
        pcnt_unit_get_count(g_pcnt[a], &counts[a]);
    }
    const double buf_us = static_cast<double>(BUF_BYTES) * 1.0e6 / STEP_CLOCK_HZ;
    std::printf("PHASE %d: %s, %u steps/s per axis, marker burst of %d pulses\n", index, ph.name,
                static_cast<unsigned>(ph.speed), index + 1);
    std::printf("  ran %.2f s; EOF %" PRIu32 ", descr_err %" PRIu32 ", late pulses %" PRIu32 "\n",
                static_cast<double>(t1 - t0) / 1e6, g_consumed, g_errors, g_late);
    if (g_errors != 0) {
        std::printf("  STREAM STOPPED: first descriptor error %.3f s after the start\n",
                    static_cast<double>(g_t_err_us - t0) / 1e6);
    }
    std::printf("  lookahead floor: %" PRIu32 " of %u buffers owned by the DMA at an interrupt = %.1f ms of %.1f ms;"
                " while a flash operation ran: %" PRIu32 " = %.1f ms\n",
                g_min_owned, static_cast<unsigned>(RING_BUFS), g_min_owned * buf_us / 1000.0,
                RING_BUFS * buf_us / 1000.0, g_min_owned_busy, g_min_owned_busy * buf_us / 1000.0);
    std::printf("  interrupt-to-interrupt: min %.1f us, max %.1f us (nominal %.1f us); max while a flash"
                " operation ran %.1f us\n",
                static_cast<double>(g_dt_min) / CPU_MHZ, static_cast<double>(g_dt_max) / CPU_MHZ, buf_us,
                static_cast<double>(g_dt_max_busy) / CPU_MHZ);
    const double active_us = static_cast<double>(g_t_end_us - g_t_first_us);
    std::printf("  fill (%s): max %.1f us, mean %.1f us, core 1 load %.1f %% while stepping\n",
                FILL_TASK ? "task, float" : "interrupt, integer", static_cast<double>(g_isr_max) / CPU_MHZ,
                g_active_eofs ? static_cast<double>(g_isr_cycles_at_end) / CPU_MHZ / g_active_eofs : 0.0,
                active_us > 0 ? static_cast<double>(g_isr_cycles_at_end) / CPU_MHZ * 100.0 / active_us : 0.0);
#if FILL_TASK
    std::printf("  fill in a task: longest wait from the interrupt to the start of the refill %.1f us;"
                " during a flash operation %.1f us (lookahead %.1f us)\n",
                static_cast<double>(g_wake_max) / CPU_MHZ, static_cast<double>(g_wake_max_busy) / CPU_MHZ,
                RING_BUFS * buf_us);
    std::printf("  fill in a task: longest gap between two refill starts %.1f us (a stall of the task)\n",
                static_cast<double>(g_refill_gap_max) / CPU_MHZ);
#endif
    std::printf("  core 1 ticker (1 ms tick): longest interval between two runs %.2f ms\n",
                static_cast<double>(g_tick_gap_max) / CPU_MHZ / 1000.0);
    const char* name = "XYZ";
    bool all_ok = true;
    for (int a = 0; a < AXES; ++a) {
        const bool ok = static_cast<uint32_t>(counts[a]) == g_axis[a].n_total;
        all_ok = all_ok && ok;
        std::printf("  %c: v %6" PRIu32 " expected %10" PRIu32 " PCNT %10d  %s\n", name[a], g_axis[a].v,
                    g_axis[a].n_total, counts[a], ok ? "ok" : "MISMATCH");
    }
    std::printf("  flash operations (%s, %" PRIu32 " failed):\n",
                ph.flash == F_NONE ? "none" : (ph.flash == F_NVS ? "NVS" : "raw"), g_flash_errors);
    printOps();
#if EXP6_CAN
    const uint32_t gap = can_gap_max > can_open_gap ? can_gap_max : can_open_gap;
    std::printf("  CAN: %" PRIu32 " frames sent, %" PRIu32 " failed, %" PRIu32 " bus-off, %" PRIu32
                " bus errors; longest gap between transmit-done callbacks %.2f ms (open gap at the end %.2f ms)\n",
                can_frames - g_can_mark.frames, can_failures - g_can_mark.failures,
                can_busoff - g_can_mark.busoff, can_errors - g_can_mark.errors,
                static_cast<double>(gap) / CPU_MHZ / 1000.0, static_cast<double>(can_open_gap) / CPU_MHZ / 1000.0);
    if (can_info_ok) {
        static const char* const STATE[] = {"error-active", "error-warning", "error-passive", "bus-off"};
        const unsigned st = static_cast<unsigned>(can_status.state);
        std::printf("  CAN node at the stop: %s, tx error count %u, rx error count %u, bus errors since enable %"
                    PRIu32 "\n",
                    st < 4 ? STATE[st] : "unknown", static_cast<unsigned>(can_status.tx_error_count),
                    static_cast<unsigned>(can_status.rx_error_count), can_record.bus_err_num);
    }
#endif
    if (!flash_settled) {
        std::printf("  FLASH TASK STILL BUSY after the 6 s wait: its statistics and the next phase are unreliable\n");
    }
    std::printf("  flash iterations that ran an operation after the phase had settled: %" PRIu32 "\n", late_ops);
    std::printf("  RESULT %s\n", (all_ok && g_errors == 0 && g_late == 0 && flash_settled &&
                                  g_flash_errors == 0 && late_ops == 0)
                                     ? "PASS"
                                     : "FAIL");
    std::fflush(stdout);
}

void printConfig()
{
    std::printf("fill path: %s\n", FILL_TASK ? "task on core 1, float" : "end-of-frame interrupt on core 1, integer");
    std::printf("CAN chain: %s\n", !EXP6_CAN ? "off"
                                   : EXP6_CAN_MODE == 0 ? "on (GPIO 14 TX / 21 RX, jumper between them, self-test + loopback)"
                                   : EXP6_CAN_MODE == 1 ? "on (SN65HVD230 on GPIO 14 / 21, no jumper, self-test, no loopback)"
                                                        : "on (SN65HVD230 on GPIO 14 / 21, no jumper, normal mode)");
#ifdef CONFIG_FREERTOS_IN_IRAM
    std::printf("CONFIG_FREERTOS_IN_IRAM=y\n");
#else
    std::printf("CONFIG_FREERTOS_IN_IRAM not set\n");
#endif
#ifdef CONFIG_TWAI_ISR_CACHE_SAFE
    std::printf("CONFIG_TWAI_ISR_CACHE_SAFE=y\n");
#else
    std::printf("CONFIG_TWAI_ISR_CACHE_SAFE not set\n");
#endif
#ifdef CONFIG_TWAI_IO_FUNC_IN_IRAM
    std::printf("CONFIG_TWAI_IO_FUNC_IN_IRAM=y\n");
#else
    std::printf("CONFIG_TWAI_IO_FUNC_IN_IRAM not set\n");
#endif
#ifdef CONFIG_SPI_FLASH_AUTO_SUSPEND
    std::printf("CONFIG_SPI_FLASH_AUTO_SUSPEND=y\n");
#else
    std::printf("CONFIG_SPI_FLASH_AUTO_SUSPEND not set\n");
#endif
#ifdef CONFIG_SPI_FLASH_BYPASS_BLOCK_ERASE
    std::printf("CONFIG_SPI_FLASH_BYPASS_BLOCK_ERASE=y (block erase is replaced by sector erases)\n");
#else
    std::printf("CONFIG_SPI_FLASH_BYPASS_BLOCK_ERASE not set\n");
#endif
#ifdef CONFIG_SPI_FLASH_YIELD_DURING_ERASE
    std::printf("CONFIG_SPI_FLASH_YIELD_DURING_ERASE=y (yield after %d ms)\n",
                CONFIG_SPI_FLASH_ERASE_YIELD_DURATION_MS);
#else
    std::printf("CONFIG_SPI_FLASH_YIELD_DURING_ERASE not set\n");
#endif
    uint32_t id = 0;
    if (esp_flash_read_id(nullptr, &id) == ESP_OK) {
        std::printf("flash chip id 0x%06" PRIX32 "\n", id);
    }
    const esp_partition_t* scratch = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, static_cast<esp_partition_subtype_t>(SCRATCH_SUBTYPE), "scratch");
    if (scratch != nullptr) {
        std::printf("scratch partition at 0x%06" PRIX32 ", %" PRIu32 " KB (64 KB aligned: %s)\n",
                    scratch->address, scratch->size / 1024, scratch->address % BLOCK == 0 ? "yes" : "NO");
    } else {
        std::printf("scratch partition NOT FOUND: raw phases will run without flash activity;"
                    " check that the environment uses partitions_exp6.csv\n");
    }
}

}  // namespace

extern "C" void app_main()
{
    vTaskPrioritySet(nullptr, 10);
    // Drivers disabled before anything else, and never driven low.
    gpio_config_t cfg{};
    cfg.pin_bit_mask = (1ULL << static_cast<uint32_t>(DRIVER_ENABLE)) | (1ULL << static_cast<uint32_t>(MARKER));
    cfg.mode = GPIO_MODE_OUTPUT;
    gpio_config(&cfg);
    gpio_set_level(DRIVER_ENABLE, 1);
    gpio_set_level(MARKER, 0);

    std::printf("\n=== step-generation experiment 6: flash writes during motion, %d s phases ===\n", EXP6_PHASE_S);
    std::printf("DRIVER_ENABLE (GPIO 8) held high: drivers disabled. No motors.\n");
    std::printf("analyser map: D0 STEP_X D1 DIR_X D2 STEP_Y D3 DIR_Y D4 STEP_Z D5 DIR_Z D6 EN D7 marker\n");
    std::printf("marker: a burst of phase number + 1 short pulses, then high for the duration of each flash op\n");
    printConfig();
    esp_log_level_set("esp_twai", ESP_LOG_NONE);

    const esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err != ESP_OK) {
        std::printf("nvs_flash_init failed (%d): the NVS phase will not run\n", static_cast<int>(nvs_err));
    }
    xTaskCreatePinnedToCore(flashTask, "flash", 4096, nullptr, 6, nullptr, 0);
    xTaskCreatePinnedToCore(tickerTask, "ticker", 2048, nullptr, 2, nullptr, 1);
#if EXP6_CAN
    xTaskCreatePinnedToCore(canTask, "can", 4096, nullptr, 4, nullptr, 0);
#endif
    xTaskCreatePinnedToCore(setupStreamCore1, "setup1", 4096, xTaskGetCurrentTaskHandle(), 5, nullptr, 1);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    std::printf("capture starts in 10 s; %d phases of %d s, about %d s in all\n",
                static_cast<int>(sizeof(PHASES) / sizeof(PHASES[0])), EXP6_PHASE_S,
                static_cast<int>(sizeof(PHASES) / sizeof(PHASES[0])) * (EXP6_PHASE_S + 5));
    std::fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(10000));
    int index = 0;
    for (const Phase& ph : PHASES) {
        runPhase(index++, ph);
    }
    std::printf("\n=== experiment 6 complete; reset the board to run again ===\n");
    std::fflush(stdout);
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        std::printf("[idle]\n");
        std::fflush(stdout);
    }
}
