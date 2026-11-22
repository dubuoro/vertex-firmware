// The three experiments of the main board. Each is defined in its own file, empty unless its
// mode is the one this image was built for.
#pragma once

namespace modes {

void runLink();   // L1, link_main.cpp
void runClock();  // L2, clock_main.cpp
void runLoss();   // L4, loss_main.cpp
void runStepsCan();  // L3a, l3_main.cpp
void runFailsafe();  // #26, failsafe_main.cpp
void runKatapult();  // #24, katapult_main.cpp
void runTickBench();  // #33, tickbench_main.cpp

}  // namespace modes
