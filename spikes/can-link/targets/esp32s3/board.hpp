// CAN link spike, main board pins. Source: docs/architecture/hardware.md section 1.1. Nothing
// else is configured by this spike.
#pragma once

#include <driver/gpio.h>

namespace board {

inline constexpr gpio_num_t CAN_TX = GPIO_NUM_14;         // to the SN65HVD230 transceiver module
inline constexpr gpio_num_t CAN_RX = GPIO_NUM_21;
inline constexpr gpio_num_t DRIVER_ENABLE = GPIO_NUM_8;   // active low; driven high, stays high
inline constexpr gpio_num_t MARKER = GPIO_NUM_2;          // the free GPIO 2 (hardware.md 1.1): analyser D0

}  // namespace board
