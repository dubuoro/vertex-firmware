// The three experiments of the toolhead. Each is defined in its own file, empty unless its mode
// is the one this image was built for. None returns.
#pragma once

namespace modes {

[[noreturn]] void runLink();   // L1, link_tool.cpp
[[noreturn]] void runClock();  // L2, clock_tool.cpp
[[noreturn]] void runLoss();   // L4, loss_tool.cpp
[[noreturn]] void runSteps();  // L3 step 2, l3_tool.cpp
[[noreturn]] void runStepsCan();  // L3a, l3a_tool.cpp
[[noreturn]] void runHotend();  // #21 step 2, hotend_tool.cpp
[[noreturn]] void runFailsafe();  // #26 over CAN, failsafe_tool.cpp
[[noreturn]] void runTickBench();  // #33, tickbench_tool.cpp

}  // namespace modes
