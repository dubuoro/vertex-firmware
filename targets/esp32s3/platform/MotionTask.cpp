#include "MotionTask.hpp"

#include <cstdint>

#include "esp_cpu.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace vertex::platform
{

namespace
{

constexpr uint32_t STACK_BYTES = 4096;
constexpr BaseType_t MOTION_CORE = 1; // the core of the step interrupt (resources §1)

struct Job
{
    motion::Motion* motion;
    StepOutput* steps;
};

void motionTask(void* context)
{
    const Job& job = *static_cast<const Job*>(context);
    for (;;) {
        // A tick is far inside the 32 ms the parts are prepared ahead, unless 64 parts last less
        // (TODO(#130)). A wake from the step interrupt would put FreeRTOS code, and its strings
        // in flash, on the step path.
        vTaskDelay(1);
#ifdef VERTEX_BENCH
        const uint32_t filled = job.steps->fillCycles();
        const uint32_t begin = esp_cpu_get_cycle_count();
#endif
        job.motion->service();
#ifdef VERTEX_BENCH
        job.steps->countService(esp_cpu_get_cycle_count() - begin -
                                (job.steps->fillCycles() - filled));
#endif
    }
}

} // namespace

core::Status startMotionTask(motion::Motion& motion, StepOutput& steps)
{
    static StackType_t stack[STACK_BYTES];
    static StaticTask_t task;
    static Job job;
    job = {&motion, &steps};
    const TaskHandle_t handle =
        xTaskCreateStaticPinnedToCore(motionTask, "motion", STACK_BYTES, &job,
                                      configMAX_PRIORITIES - 2, stack, &task, MOTION_CORE);
    if (handle == nullptr) {
        return core::Status::IoError;
    }
    return core::Status::Ok;
}

} // namespace vertex::platform
