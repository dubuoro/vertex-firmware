// Cost of the tick types, main board (issue #33). Throwaway. The kernels of shared/tick_bench.hpp three times against the
// CPU cycle counter (240 MHz), printed every 2 s.

#include "modes.hpp"

#include "can_link_config.hpp"

#if CAN_LINK_MODE == 10

#include <cinttypes>
#include <cstdio>

#include <esp_cpu.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "tick_bench.hpp"

namespace modes {

void runTickBench()
{
    uint32_t cycles[3][tick_bench::KERNELS];
    volatile uint32_t sink = 0;
    auto now = []() { return esp_cpu_get_cycle_count(); };
    // Interrupts of the other core and of the network do not run here: the task is alone on core 0 with its priority high.
    vTaskPrioritySet(nullptr, configMAX_PRIORITIES - 2);
    for (int run = 0; run < 3; ++run) {
        sink = tick_bench::runAll(now, cycles[run]);
    }
    for (;;) {
        std::printf("TICKBENCH main board, %" PRIu32 " iterations per kernel, cycle counter at 240 MHz (sink %" PRIu32 ")\n", tick_bench::N,
                    static_cast<uint32_t>(sink));
        for (uint32_t k = 0; k < tick_bench::KERNELS; ++k) {
            std::printf("TICKBENCH %-28s run1 %9" PRIu32 "  run2 %9" PRIu32 "  run3 %9" PRIu32 "  cycles per iteration %.2f\n", tick_bench::NAMES[k],
                        cycles[0][k], cycles[1][k], cycles[2][k],
                        static_cast<double>(cycles[1][k]) / static_cast<double>(tick_bench::N));
        }
        std::fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

}  // namespace modes

#else

namespace modes {
void runTickBench() {}
}  // namespace modes

#endif
