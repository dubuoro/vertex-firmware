// Hotend loop cost, toolhead (issue #21, step 2). Throwaway. No CAN: this image is the toolhead alone.
//
// The loop itself, its pins and what the analyser reads are in hotend_loop.hpp, shared with the image that
// runs it beside the step stream (toolhead_l3a_hotend). Run with the heater PHYSICALLY DISCONNECTED and a
// resistor from PA3 to ground in place of the NTC. The firmware reports nothing: the resistor in place is
// written down by hand.
//   D0  PB3  the heater mirror   D1  PD3  one control iteration   D2  PB4  the fault marker   D3  PB9  the path

#include "board.hpp"
#include "can_link_config.hpp"
#include "modes.hpp"

#if CAN_LINK_MODE == 7

#include "hotend_loop.hpp"

namespace modes {

void runHotend()
{
    hotend_loop::Loop loop;
    if (!loop.init()) {
        board::fatalBlink(250);
    }
    for (;;) {
        board::kickWatchdog();
        loop.service();
    }
}

}  // namespace modes

#else

namespace modes {
void runHotend()
{
    for (;;) {
    }
}
}  // namespace modes

#endif
