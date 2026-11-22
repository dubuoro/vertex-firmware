// CAN link spike (issue #19), toolhead entry (EBB42 CAN v1.2). Throwaway.
// Mode (L1 link, L2 clock, L4 loss) is chosen at build time by the environment.
//
// No heater, thermistor or fan pin is configured anywhere in this image: they are not in
// docs/architecture/hardware.md, so they stay in their reset state.

#include "board.hpp"
#include "can_driver.hpp"
#include "can_link_config.hpp"
#include "modes.hpp"

int main()
{
#ifdef CAN_LINK_APP_OFFSET
    // Behind Katapult the vector table is at the start of this image, not at the start of the flash, and the
    // startup code of the HAL leaves VTOR at 0. Nothing is enabled yet, so no interrupt can see the wrong table.
    SCB->VTOR = FLASH_BASE + CAN_LINK_APP_OFFSET;
#endif
    // Before anything else: the extruder driver off, STEP and DIR low, the marker low.
    board::enterSafeState();
    if (!board::initClocks()) {
        board::fatalBlink(100);  // fast blink: the crystal did not start
    }
    board::initTimer();
    board::initWatchdog();

    switch (can_link::MODE) {
    case can_link::MODE_LINK: modes::runLink();
    case can_link::MODE_CLOCK: modes::runClock();
    case can_link::MODE_STEPS: modes::runSteps();
    case can_link::MODE_STEPS_CAN: modes::runStepsCan();
    case can_link::MODE_HOTEND: modes::runHotend();
    case can_link::MODE_FAILSAFE: modes::runFailsafe();
    case can_link::MODE_TICKBENCH: modes::runTickBench();
    default: modes::runLoss();
    }
}
