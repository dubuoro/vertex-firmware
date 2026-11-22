// Cost of the tick types, toolhead (issue #33). Throwaway. No heater or motor is involved: the image runs the kernels
// of shared/tick_bench.hpp three times against TIM2 counting at the system clock (64 MHz, one count per CPU cycle on
// the Cortex-M0+), then sends the results forever as CAN frames (identifier 0x250: kernel, run, cycles over N
// iterations, N / 1000), one frame each 20 ms, for the main board to print.

#include "modes.hpp"

#include "can_link_config.hpp"

#if CAN_LINK_MODE == 10

#include "board.hpp"
#include "can_driver.hpp"
#include "tick_bench.hpp"

namespace {

uint32_t g_cycles[3][tick_bench::KERNELS];
volatile uint32_t g_sink;

}  // namespace

namespace modes {

void runTickBench()
{
    can_driver::init(nullptr);
    // Free-running at the system clock: one count per cycle, for the kernels only.
    TIM2->PSC = 0;
    TIM2->EGR = TIM_EGR_UG;
    auto now = []() { return TIM2->CNT; };
    for (int run = 0; run < 3; ++run) {
        board::kickWatchdog();
        g_sink = tick_bench::runAll(now, g_cycles[run]);
    }
    for (;;) {
        for (uint32_t run = 0; run < 3; ++run) {
            for (uint32_t k = 0; k < tick_bench::KERNELS; ++k) {
                board::kickWatchdog();
                uint8_t data[8];
                const uint32_t c = g_cycles[run][k];
                data[0] = static_cast<uint8_t>(k);
                data[1] = static_cast<uint8_t>(run);
                data[2] = static_cast<uint8_t>(c & 0xFFU);
                data[3] = static_cast<uint8_t>((c >> 8U) & 0xFFU);
                data[4] = static_cast<uint8_t>((c >> 16U) & 0xFFU);
                data[5] = static_cast<uint8_t>(c >> 24U);
                data[6] = static_cast<uint8_t>(tick_bench::N / 1000U);
                can_driver::send(0x250, data, 7);
                HAL_Delay(20);
            }
        }
    }
}

}  // namespace modes

#else

namespace modes {
void runTickBench() { for (;;) {} }
}  // namespace modes

#endif
