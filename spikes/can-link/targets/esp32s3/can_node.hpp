// CAN link spike (issue #19), main board: the TWAI node and its transmit discipline. Throwaway.
//
// Why transmit goes through here: #17 found that queueing a frame from a task raced the
// transmit-done interrupt inside the driver (assert "should always get frame at this moment"),
// and that chaining the next frame from the on_tx_done callback does not. So a frame is only
// ever submitted either (a) from the driver's own interrupt callbacks, or (b) from a task on
// the SAME core as that interrupt, inside a critical section that masks it. Everything in this
// spike runs on core 0 for that reason.
//
// The driver keeps a pointer to the frame until it is sent, so frames live in a slot ring and
// a slot is reused only after the frame in it completed (outstanding <= QUEUE_DEPTH < SLOTS).
#pragma once

#include <cstdint>

#include <esp_attr.h>
#include <esp_err.h>

// IDF's own twai_types.h trips -Wconversion in two inline functions; that is not this spike's
// code, so the warning is off for the include only. IRAM_ATTR goes on the declarations here and
// not on the definitions (the macro numbers its sections, and two copies conflict).
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#include <esp_twai_types.h>
#pragma GCC diagnostic pop

namespace can_node {

struct RxFrame {
    uint16_t id;
    uint8_t dlc;
    uint8_t data[8];
};

struct Hooks {
    // Both run in the TWAI interrupt: no logging, no blocking.
    void (*on_rx)(const RxFrame& frame);
    void (*on_tx_done)(uint16_t id, bool ok);
};

struct Counters {
    volatile uint32_t submitted;         // frames accepted by the driver
    volatile uint32_t done_ok;           // transmit-done, success
    volatile uint32_t done_fail;         // transmit-done, failure
    volatile uint32_t rejected_full;     // not submitted: too many outstanding
    volatile uint32_t rejected_busoff;   // not submitted: node is bus-off
    volatile uint32_t rejected_driver;   // driver returned an error
    volatile uint32_t lost_in_busoff;    // accepted, no transmit-done ever came (found at recovery, #51)
    volatile uint32_t bus_off_events;
    volatile uint32_t bus_off_recoveries;
    volatile int64_t last_bus_off_us;    // esp_timer time of the last bus-off, 0 if none
};

struct Info {
    twai_error_state_t state;
    uint16_t tec;
    uint16_t rec;
    uint32_t bus_errors;
};

inline constexpr uint32_t QUEUE_DEPTH = 8;

esp_err_t init(const Hooks& hooks);

bool submit(uint16_t id, const uint8_t* data, uint8_t dlc);        // task context, core 0
bool IRAM_ATTR submitFromIsr(uint16_t id, const uint8_t* data, uint8_t dlc); // inside the hooks only
uint32_t IRAM_ATTR outstanding();
bool IRAM_ATTR isBusOff();
Info info();
const Counters& counters();

// Task context. If the node went bus-off: say so, wait `delay_ms`, start the recovery and say
// so. The recovery is never automatic; a bus-off that nobody calls this for stays bus-off.
// Returns true if a recovery was started by this call.
bool serviceBusOff(uint32_t delay_ms);

const char* stateName(twai_error_state_t state);

}  // namespace can_node
