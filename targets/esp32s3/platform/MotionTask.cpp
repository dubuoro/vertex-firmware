#include "MotionTask.hpp"

#include <atomic>
#include <cstdint>
#include <memory>

#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "Platform.hpp"
#include "vertex/core/Heartbeat.hpp"
#include "vertex/core/assertion.hpp"

namespace vertex::platform
{

namespace
{

constexpr uint32_t STACK_BYTES = 4096;
constexpr BaseType_t MOTION_CORE = 1; // the core of the step interrupt (resources §1)

// A state task that has not passed for this long, with the output running, is hung (#26). The
// planner would otherwise go on feeding the ring for the whole queue. Over 63 ms: a driver that
// does not answer holds the state task for three reads of 20 ms each, and that is a lost driver to
// report (#133), not a hung task. Not yet measured against the longest pass under load.
constexpr core::Ticks STATE_BEAT_LIMIT{200'000}; // 100 ms of 0.5 us ticks

#ifdef VERTEX_BENCH
TaskHandle_t motion_handle = nullptr;
std::atomic<uint32_t> longest_service_gap_us{0};
std::atomic<uint32_t> longest_state_gap_us{0};
std::atomic<bool> clear_gaps{false};

struct Mark
{
    uint32_t cycles;
    uint32_t filled;
};

// Read again if a fill came in between, or a pass would subtract a fill it does not hold.
Mark mark(const StepOutput& steps)
{
    Mark m{};
    do {
        m.filled = steps.fillCycles();
        m.cycles = esp_cpu_get_cycle_count();
    } while (m.filled != steps.fillCycles());
    return m;
}
#endif

struct Job
{
    motion::Motion* motion;
    StepOutput* steps;
    const hal::ITickSource* clock;
    const std::atomic<uint32_t>* state_passes;
};

void motionTask(void* context)
{
    const Job& job = *static_cast<const Job*>(context);
    core::HeartbeatWatch state_watch(STATE_BEAT_LIMIT);
    state_watch.rearm(job.clock->now(), job.state_passes->load(std::memory_order_relaxed));
#ifdef VERTEX_BENCH
    uint32_t last_begin = esp_cpu_get_cycle_count();
#endif
    for (;;) {
        // A tick is far inside the 32 ms the parts are prepared ahead, and inside the 4 ms that
        // the shortest parts cover (ADR 0018): 2.2 ms with the network and a streamed job (#176).
        // A wake from the step interrupt would put FreeRTOS code, and its strings in flash, on the
        // step path.
        vTaskDelay(1);
#ifdef VERTEX_BENCH
        const Mark begin = mark(*job.steps);
        if (clear_gaps.exchange(false)) {
            longest_service_gap_us.store(0);
            longest_state_gap_us.store(0);
            state_watch.clearLongest();
        }
        const uint32_t gap_us = (begin.cycles - last_begin) / esp_rom_get_cpu_ticks_per_us();
        if (gap_us > longest_service_gap_us.load(std::memory_order_relaxed)) {
            longest_service_gap_us.store(gap_us, std::memory_order_relaxed);
        }
        last_begin = begin.cycles;
#endif
        job.motion->service();
#ifdef VERTEX_BENCH
        const Mark end = mark(*job.steps);
        if (end.filled >= begin.filled) { // lower after a `!fill` in mid pass: not counted
            job.steps->countService(end.cycles - begin.cycles - (end.filled - begin.filled));
        }
#endif
        const core::Tick now = job.clock->now();
        const uint32_t passes = job.state_passes->load(std::memory_order_relaxed);
        if (!job.steps->running() && !bedHeaterOnNow()) {
            state_watch.rearm(now, passes); // nothing is put out: nothing to cut
        } else if (state_watch.stale(now, passes)) {
            cutOutputsNow(core::EstopReason::Watchdog);
        }
#ifdef VERTEX_BENCH
        longest_state_gap_us.store(state_watch.longest().count() / 2U, std::memory_order_relaxed);
#endif
    }
}

} // namespace

motion::Motion::Store& motionStore()
{
    void* const memory = heap_caps_malloc(sizeof(motion::Motion::Store), MALLOC_CAP_SPIRAM);
    VERTEX_ALWAYS_ASSERT(memory != nullptr);
    return *new (memory) motion::Motion::Store{};
}

core::Status startMotionTask(motion::Motion& motion, StepOutput& steps,
                             const hal::ITickSource& clock,
                             const std::atomic<uint32_t>& state_passes)
{
    static StackType_t stack[STACK_BYTES];
    static StaticTask_t task;
    static Job job;
    job = {&motion, &steps, &clock, &state_passes};
    const TaskHandle_t handle =
        xTaskCreateStaticPinnedToCore(motionTask, "motion", STACK_BYTES, &job,
                                      configMAX_PRIORITIES - 2, stack, &task, MOTION_CORE);
    if (handle == nullptr) {
        return core::Status::IoError;
    }
#ifdef VERTEX_BENCH
    motion_handle = handle;
#endif
    return core::Status::Ok;
}

#ifdef VERTEX_BENCH
void suspendMotionTask()
{
    if (motion_handle != nullptr) {
        vTaskSuspend(motion_handle);
    }
}

BeatGaps beatGaps(bool clear)
{
    const BeatGaps gaps{longest_service_gap_us.load(), longest_state_gap_us.load()};
    if (clear) {
        clear_gaps.store(true);
    }
    return gaps;
}
#endif

} // namespace vertex::platform
