// CAN link spike (issue #19), toolhead: FDCAN2 in classic mode at 1 Mbit/s. Throwaway.
//
// Reception is in the FDCAN interrupt (priority 1): the TIM2 counter is read as the first thing
// in the handler, and the frames are handed to a hook with that time. Transmission is from the
// main loop only. Bus-off is recovered by the main loop, explicitly, after a visible delay.
#pragma once

#include <cstdint>

namespace can_driver {

struct RxMsg {
    uint16_t id;
    uint8_t dlc;
    uint8_t data[8];
};

// entry_us: TIM2 at the first instruction of the interrupt. fifo_fill: frames in RX FIFO 0 when
// the interrupt started; the timestamp belongs to the frame only when this is 1 (a second frame
// waiting means the first one's reception ended before the interrupt was entered).
using RxHook = void (*)(const RxMsg& msg, uint32_t entry_us, uint32_t fifo_fill);

// Configures FDCAN2, the filters (identifiers 0x001 to 0x3FF accepted, the rest rejected),
// interrupts, and starts the node. False if the HAL refused.
bool init(RxHook hook);

// The e-stop frame (identifier 0x000) goes to RX FIFO 1, not behind the frames of FIFO 0, and is
// handed to this hook first in the interrupt (#26). No hook: the frame is read and dropped.
using EstopHook = void (*)(const RxMsg& msg, uint32_t entry_us);
void setEstopHook(EstopHook hook);

// Main loop only. False if the transmit FIFO is full (counted by the caller).
bool send(uint16_t id, const uint8_t* data, uint8_t dlc);

struct Errors {
    uint8_t tec;
    uint8_t rec;
    uint8_t bus_state;  // wire::BusState
};
Errors errors();

// Bus-off bookkeeping, written by the interrupt.
extern volatile uint32_t g_bus_off_events;
extern volatile uint32_t g_bus_off_uptime_s;  // uptime at the last bus-off
extern volatile uint32_t g_rx_fifo_lost;

// Main loop: if the controller went bus-off, wait `delay_ms` then leave init mode, which starts
// the hardware's recovery sequence (128 x 11 recessive bits). Returns true when it did.
bool serviceBusOff(uint32_t delay_ms);

}  // namespace can_driver
