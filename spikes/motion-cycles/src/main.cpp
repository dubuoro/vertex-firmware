// Cycle-cost spike (#20, #33). Runs the model of spikes/motion-architecture on the ESP32-S3 and
// counts CPU cycles with the cycle counter. Throwaway. Drives no pin, no motor, no heater.
//
// Three measurements, each printed as RESULT lines:
//   A. tick width: load + add (+ compare) of a 32-bit and a 64-bit value in an array, per element
//      (#33). A struct field is loaded, so the load is part of the cost.
//   B. planner: cycles per addMove and per block visit, full and incremental passes, passes every
//      K adds (#20, decision 3 and the value of K), on 0.1 mm collinear blocks and on random moves.
//   C. generator: cycles per fill() of one 1 KB buffer (512 us) in float and in integer mode,
//      one axis and three axes at the rate limit (#20, decision 3).
//
// Each timed region runs with interrupts off so that the interrupts of the system are not in the
// figure; in a real print they are, and are measured by experiment 8 of #22. The code runs from
// flash through the instruction cache: each case warms up first, so the figures are for hot
// caches. The empty region (two counter reads) is measured and printed as the baseline; the
// figures are not corrected by it.
#include <cstdint>
#include <cstdio>
#include <initializer_list>

#include "esp_cpu.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "generator.h"
#include "planner.h"
#include "sdkconfig.h"

using namespace vertex::spike;

namespace
{

inline uint32_t cycles()
{
    return esp_cpu_get_cycle_count();
}

struct Acc
{
    uint64_t sum = 0;
    uint64_t n = 0;
    uint32_t max = 0;
    void add(uint32_t c)
    {
        sum += c;
        ++n;
        max = c > max ? c : max;
    }
    double mean() const { return n ? static_cast<double>(sum) / static_cast<double>(n) : 0.0; }
};

// Runs `expr` with interrupts off and adds its cycles to `acc`.
#define TIMED(acc, expr)                  \
    do {                                  \
        portDISABLE_INTERRUPTS();         \
        const uint32_t t0_ = cycles();    \
        expr;                             \
        const uint32_t t1_ = cycles();    \
        portENABLE_INTERRUPTS();          \
        (acc).add(t1_ - t0_);             \
    } while (0)

// The idle task has to run now and then, or the task watchdog fires.
void yieldEvery(uint32_t i, uint32_t every)
{
    if ((i % every) == 0) {
        vTaskDelay(1);
    }
}

uint32_t g_seed = 12345U;
float rnd()
{
    g_seed = g_seed * 1664525U + 1013904223U;
    return static_cast<float>(g_seed >> 8) / 16777216.0F;
}

// ---------------------------------------------------------------- A: tick width

constexpr size_t N = 2048;
uint32_t g_a32[N];
uint64_t g_a64[N];

__attribute__((noinline)) uint32_t loadAdd32()
{
    uint32_t acc = 0;
    for (size_t i = 0; i < N; ++i) {
        acc += g_a32[i];
    }
    return acc;
}
__attribute__((noinline)) uint32_t loadAdd64()
{
    uint64_t acc = 0;
    for (size_t i = 0; i < N; ++i) {
        acc += g_a64[i];
    }
    return static_cast<uint32_t>(acc);
}
__attribute__((noinline)) uint32_t loadAddCmp32(uint32_t thr)
{
    uint32_t acc = 0;
    uint32_t cnt = 0;
    for (size_t i = 0; i < N; ++i) {
        acc += g_a32[i];
        if (acc > thr) {
            ++cnt;
        }
    }
    return cnt + acc;
}
__attribute__((noinline)) uint32_t loadAddCmp64(uint64_t thr)
{
    uint64_t acc = 0;
    uint32_t cnt = 0;
    for (size_t i = 0; i < N; ++i) {
        acc += g_a64[i];
        if (acc > thr) {
            ++cnt;
        }
    }
    return cnt + static_cast<uint32_t>(acc);
}

void measureTicks()
{
    for (size_t i = 0; i < N; ++i) {
        const uint32_t v = static_cast<uint32_t>(rnd() * 1000.0F);
        g_a32[i] = v;
        g_a64[i] = v;
    }
    Acc empty;
    for (int r = 0; r < 64; ++r) {
        TIMED(empty, (void)0);
    }
    printf("RESULT A baseline: two counter reads %.1f cycles\n", empty.mean());
    volatile uint32_t sink = 0;
    // The threshold is above the running sum for the first part of the array and below it after,
    // so the compare is taken both ways.
    const uint32_t thr32 = 500U * N / 2U;
    const uint64_t thr64 = thr32;
    Acc a1;
    Acc a2;
    Acc a3;
    Acc a4;
    for (int r = 0; r < 64; ++r) {
        TIMED(a1, sink = sink + loadAdd32());
        TIMED(a2, sink = sink + loadAdd64());
        TIMED(a3, sink = sink + loadAddCmp32(thr32));
        TIMED(a4, sink = sink + loadAddCmp64(thr64));
        yieldEvery(static_cast<uint32_t>(r), 8);
    }
    const double e = static_cast<double>(N);
    printf("RESULT A load+add 32-bit %.2f cycles per element, 64-bit %.2f\n", a1.mean() / e,
           a2.mean() / e);
    printf("RESULT A load+add+compare 32-bit %.2f cycles per element, 64-bit %.2f\n", a3.mean() / e,
           a4.mean() / e);
}

// ---------------------------------------------------------------- B: planner

Planner g_planner;

struct PlannerCase
{
    const char* name;
    bool incremental;
    size_t k;
};

void measurePlannerCollinear(const PlannerCase& c)
{
    PlannerConfig pc;
    pc.depth = Planner::MAX_DEPTH;
    pc.incremental = c.incremental;
    pc.recalc_every = c.k;
    g_planner.init(pc);
    float x = 0.0F;
    auto add = [&]() {
        x += 0.1F;
        const float t[AXES] = {x, 0.0F, 0.0F};
        return g_planner.addMove(t, 0.0F, 500.0F);
    };
    while (g_planner.size() < Planner::MAX_DEPTH) {
        if (add() != Status::Ok) {
            break;
        }
    }
    PlannedBlock pb;
    Acc acc;
    PlannerOps before;
    for (uint32_t i = 0; i < 2000; ++i) {
        (void)g_planner.pop(pb);
        if (i == 500) {
            before = g_planner.ops();
            acc = Acc{};
        }
        if (i < 500) {
            (void)add();
        } else {
            Status st = Status::Ok;
            TIMED(acc, st = add());
            if (st != Status::Ok) {
                printf("RESULT B add failed at %u\n", static_cast<unsigned>(i));
                return;
            }
        }
        yieldEvery(i, 32);
    }
    const PlannerOps& o = g_planner.ops();
    const double visits =
        static_cast<double>(o.backward_visits + o.forward_visits - before.backward_visits -
                            before.forward_visits);
    printf("RESULT B collinear 0.1 mm, feed 500, depth %u, %s: %.0f cycles per add (max %u), %.1f "
           "visits per add, %.1f cycles per visit\n",
           static_cast<unsigned>(Planner::MAX_DEPTH), c.name, acc.mean(), static_cast<unsigned>(acc.max),
           visits / static_cast<double>(acc.n),
           visits > 0.0 ? static_cast<double>(acc.sum) / visits : 0.0);
}

void measurePlannerRandom(bool incremental)
{
    PlannerConfig pc;
    pc.depth = Planner::MAX_DEPTH;
    pc.incremental = incremental;
    g_planner.init(pc);
    g_seed = 777U;
    float p[AXES] = {};
    Acc acc;
    PlannerOps before;
    PlannedBlock pb;
    uint32_t adds = 0;
    for (uint32_t i = 0; adds < 4000; ++i) {
        if (g_planner.size() >= Planner::MAX_DEPTH || (rnd() < 0.45F && !g_planner.empty())) {
            (void)g_planner.pop(pb);
            continue;
        }
        const float len = rnd() < 0.7F ? 0.1F : 0.1F + rnd() * 30.0F;
        const float turn = rnd();
        float dir[AXES] = {1.0F, 0.0F, 0.0F};
        if (turn < 0.05F) {
            dir[0] = -1.0F;
        } else if (turn < 0.15F) {
            dir[1] = rnd() - 0.5F;
        }
        for (int a = 0; a < AXES; ++a) {
            p[a] += dir[a] * len;
            if (p[a] > 200.0F || p[a] < -200.0F) {
                p[a] = 0.0F;
            }
        }
        const float feed = rnd() < 0.2F ? 20.0F + rnd() * 300.0F : 500.0F;
        if (adds == 500) {
            before = g_planner.ops();
            acc = Acc{};
        }
        Status st = Status::Ok;
        if (adds < 500) {
            st = g_planner.addMove(p, 0.0F, feed);
        } else {
            TIMED(acc, st = g_planner.addMove(p, 0.0F, feed));
        }
        if (st == Status::Ok) {
            ++adds;
        }
        yieldEvery(i, 32);
    }
    const PlannerOps& o = g_planner.ops();
    const double visits =
        static_cast<double>(o.backward_visits + o.forward_visits - before.backward_visits -
                            before.forward_visits);
    printf("RESULT B random moves, depth %u, %s passes: %.0f cycles per add (max %u), %.1f visits "
           "per add, %.1f cycles per visit\n",
           static_cast<unsigned>(Planner::MAX_DEPTH), incremental ? "incremental" : "full", acc.mean(),
           static_cast<unsigned>(acc.max), visits / static_cast<double>(acc.n),
           visits > 0.0 ? static_cast<double>(acc.sum) / visits : 0.0);
}

// ---------------------------------------------------------------- C: generator fill

Generator g_gen;
uint8_t g_buf[BUF_BYTES];

void measureFill(FillMode mode, bool three_axes)
{
    PlannerConfig pc;
    pc.depth = Planner::MAX_DEPTH;
    pc.incremental = true;
    pc.recalc_every = 16;
    g_planner.init(pc);
    g_gen.init(&g_planner, mode);
    float p = 0.0F;
    // 0.1 mm of path per block; with three axes each axis moves 0.1 / sqrt(3).
    const float inc = three_axes ? 0.057735F : 0.1F;
    auto topUp = [&]() {
        while (g_planner.size() < Planner::MAX_DEPTH) {
            p += inc;
            const float t[AXES] = {p, three_axes ? p : 0.0F, three_axes ? p : 0.0F};
            if (g_planner.addMove(t, 0.0F, 1000.0F) != Status::Ok) {
                break;
            }
        }
    };
    constexpr uint32_t WARM = 1500;  // 0.77 s: the speed reaches its plateau
    constexpr uint32_t RUN = 3000;
    Acc acc;
    Acc prep;  // part setup: in a task in production, not in the step interrupt
    uint64_t steps0 = 0;
    for (uint32_t i = 0; i < WARM + RUN; ++i) {
        topUp();
        if (i < WARM) {
            g_gen.fill(g_buf, BUF_BYTES);
        } else {
            if (i == WARM) {
                steps0 = g_gen.ops().steps;
            }
            TIMED(prep, g_gen.prepare(BUF_BYTES));
            TIMED(acc, g_gen.fill(g_buf, BUF_BYTES));
        }
        yieldEvery(i, 32);
    }
    const double steps = static_cast<double>(g_gen.ops().steps - steps0);
    const double per_fill = steps / static_cast<double>(acc.n);
    const double budget = 512e-6 * static_cast<double>(CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ) * 1e6;
    printf("RESULT C setup %s, %s: %.0f cycles per buffer (max %u), share of one core %.1f%% (mean) "
           "%.1f%% (max)\n",
           mode == FillMode::Float ? "float" : "integer", three_axes ? "3 axes" : "1 axis",
           prep.mean(), static_cast<unsigned>(prep.max), prep.mean() / budget * 100.0,
           static_cast<double>(prep.max) / budget * 100.0);
    printf("RESULT C fill %s, %s: %.0f cycles per buffer (max %u), %.1f steps per buffer = %.0f "
           "steps/s, %.1f cycles per step, share of one core %.1f%% (mean) %.1f%% (max); late %u "
           "spacing %u\n",
           mode == FillMode::Float ? "float" : "integer", three_axes ? "3 axes" : "1 axis", acc.mean(),
           static_cast<unsigned>(acc.max), per_fill, per_fill / 512e-6,
           per_fill > 0.0 ? acc.mean() / per_fill : 0.0, acc.mean() / budget * 100.0,
           static_cast<double>(acc.max) / budget * 100.0, static_cast<unsigned>(g_gen.lateSteps()),
           static_cast<unsigned>(g_gen.spacingViolations()));
}

void benchTask(void*)
{
    vTaskDelay(pdMS_TO_TICKS(3000));  // time to open the monitor
    printf("RESULT start: motion-cycles, CPU %d MHz, window %u parts, planner capacity %u, max depth %u\n",
           CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ, static_cast<unsigned>(WINDOW_PARTS),
           static_cast<unsigned>(Planner::CAPACITY), static_cast<unsigned>(Planner::MAX_DEPTH));
    measureTicks();
    const PlannerCase cases[5] = {{"full K=1", false, 1},
                                  {"incremental K=1", true, 1},
                                  {"incremental K=4", true, 4},
                                  {"incremental K=16", true, 16},
                                  {"incremental K=32", true, 32}};
    for (const PlannerCase& c : cases) {
        measurePlannerCollinear(c);
    }
    measurePlannerRandom(false);
    measurePlannerRandom(true);
    for (FillMode m : {FillMode::Float, FillMode::Integer}) {
        measureFill(m, false);
        measureFill(m, true);
    }
    printf("RESULT done\n");
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

}  // namespace

extern "C" void app_main()
{
    xTaskCreatePinnedToCore(benchTask, "bench", 12288, nullptr, 5, nullptr, 1);
}
