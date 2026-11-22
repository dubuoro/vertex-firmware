// CAN link spike (issue #19), main board entry. Throwaway.
// Mode (L1 link, L2 clock, L4 loss) is chosen at build time by the environment.

#include <cstdio>

#include <driver/gpio.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "board.hpp"
#include "can_link_config.hpp"
#include "modes.hpp"

namespace {

// Safe state before anything else: the drivers stay disabled for the whole spike. The line has no pull-up
// (hardware.md 1.1, measured 2026-11-22), so it floats until this runs.
void enterSafeState()
{
    gpio_set_level(board::DRIVER_ENABLE, 1);
    gpio_set_direction(board::DRIVER_ENABLE, GPIO_MODE_OUTPUT);
    gpio_set_level(board::DRIVER_ENABLE, 1);

    gpio_set_level(board::MARKER, 0);
    gpio_set_direction(board::MARKER, GPIO_MODE_OUTPUT);
    gpio_set_level(board::MARKER, 0);
}

void modeTask(void*)
{
    switch (can_link::MODE) {
    case can_link::MODE_LINK: modes::runLink(); break;
    case can_link::MODE_CLOCK: modes::runClock(); break;
    case can_link::MODE_LOSS: modes::runLoss(); break;
    case can_link::MODE_STEPS_CAN: modes::runStepsCan(); break;
    case can_link::MODE_FAILSAFE: modes::runFailsafe(); break;
    case can_link::MODE_KATAPULT: modes::runKatapult(); break;
    case can_link::MODE_TICKBENCH: modes::runTickBench(); break;
    default: break;
    }
    vTaskDelete(nullptr);
}

}  // namespace

extern "C" void app_main(void)
{
    enterSafeState();
    std::printf("\nCAN link spike (issue #19), main board, mode %d (%s), built %s %s\n", can_link::MODE,
                can_link::MODE == can_link::MODE_LINK          ? "L1 link"
                : can_link::MODE == can_link::MODE_CLOCK       ? "L2 clock"
                : can_link::MODE == can_link::MODE_STEPS_CAN   ? "L3a steps"
                : can_link::MODE == can_link::MODE_FAILSAFE    ? "#26 fail-safe"
                : can_link::MODE == can_link::MODE_KATAPULT    ? "#24 katapult host"
                : can_link::MODE == can_link::MODE_TICKBENCH   ? "#33 tick cost"
                                                               : "L4 loss",
                __DATE__, __TIME__);
    std::printf("pins: CAN_TX GPIO %d, CAN_RX GPIO %d, marker GPIO %d, DRIVER_ENABLE GPIO %d (held high)\n",
                static_cast<int>(board::CAN_TX), static_cast<int>(board::CAN_RX), static_cast<int>(board::MARKER),
                static_cast<int>(board::DRIVER_ENABLE));
    // Core 0: the TWAI interrupt is allocated on the core that creates the node, and the
    // transmit discipline in can_node.hpp needs the submitting tasks on that same core.
    xTaskCreatePinnedToCore(modeTask, "mode", 6144, nullptr, 5, nullptr, 0);
}
