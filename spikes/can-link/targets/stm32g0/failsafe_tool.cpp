// Fail-safe, toolhead (issue #26). Throwaway. THE HEATER IS PHYSICALLY DISCONNECTED: PB13 only drives
// a pin that the analyser reads (through its mirror PB3, as hotend_loop.hpp).
//
// The toolhead acts alone (CLAUDE.md rule 3). It holds PB13 high as a heater that is on and cuts it
//   - at once, in the FDCAN interrupt, on an e-stop frame (identifier 0x000, RX FIFO 1), and
//   - when no frame of the main board has come for FS_HEATER_LINK_TIMEOUT_MS (300 ms: three SYNCs),
//     polled in the main loop at a period of microseconds (the product may use a timer compare as L4).
// PB9 is the marker: it rises at the moment of the decision to cut. The toolhead also raises its own
// e-stop at the SYNC sequence FS_TOOL_ESTOP_SEQ of the cycle: it cuts, and sends the frame to the main
// board. The test undoes a cut after FS_REARM_MS so that the cycle goes on; the product stays in ESTOP
// until a reset (state §5).

#include "modes.hpp"

#include "can_link_config.hpp"

#if CAN_LINK_MODE == 8

#include "board.hpp"
#include "can_driver.hpp"
#include "can_link_wire.hpp"

namespace {

namespace wire = can_link::wire;

constexpr uint32_t HEATER_MASK = (1U << 13) | (1U << 3);  // PB13 and its mirror PB3
constexpr uint32_t MARKER_SHIFT = 9;                      // PB9
constexpr uint32_t TIMEOUT_US = can_link::FS_HEATER_LINK_TIMEOUT_MS * 1000U;
constexpr uint32_t REARM_US = can_link::FS_REARM_MS * 1000U;
constexpr uint32_t LINK_FRESH_US = 150'000;  // a frame this recent: the link is up

volatile bool g_heater_on = false;
volatile uint32_t g_last_rx_us = 0;
volatile uint16_t g_seq = 0;
volatile bool g_seq_new = false;
volatile uint32_t g_cut_us = 0;
volatile uint16_t g_estop_rx = 0;
volatile uint16_t g_cuts_estop = 0;
volatile uint16_t g_cuts_timeout = 0;
uint8_t g_estop_tx = 0;

inline void heaterOn() { GPIOB->BSRR = HEATER_MASK; g_heater_on = true; }
inline void heaterOff() { GPIOB->BSRR = HEATER_MASK << 16U; g_heater_on = false; }
inline void markerHigh() { GPIOB->BSRR = 1U << MARKER_SHIFT; }
inline void markerLow() { GPIOB->BSRR = (1U << MARKER_SHIFT) << 16U; }

void makeOutput(GPIO_TypeDef* port, uint32_t pin)
{
    port->BSRR = 1U << (16U + pin);
    port->OSPEEDR |= 3U << (2U * pin);
    port->PUPDR &= ~(3U << (2U * pin));
    port->MODER = (port->MODER & ~(3U << (2U * pin))) | (1U << (2U * pin));
}

// The decision to cut: the marker first, so that it is the earliest edge, then the heater.
void cut(uint32_t at_us)
{
    markerHigh();
    heaterOff();
    g_cut_us = at_us;
}

// FDCAN interrupt. Every frame of the main board is a sign that the link is up.
void onRx(const can_driver::RxMsg& m, uint32_t entry_us, uint32_t)
{
    g_last_rx_us = entry_us;
    if (m.id == wire::raw(wire::Id::Sync) && m.dlc == sizeof(wire::SyncPayload)) {
        g_seq = wire::unpack<wire::SyncPayload>(m.data).seq;
        g_seq_new = true;
    }
}

// FDCAN interrupt, before any frame of FIFO 0 is read.
void onEstop(const can_driver::RxMsg& m, uint32_t entry_us)
{
    g_last_rx_us = entry_us;
    g_estop_rx = static_cast<uint16_t>(g_estop_rx + 1U);
    if (m.dlc == sizeof(wire::EstopPayload) && g_heater_on) {
        cut(entry_us);
        g_cuts_estop = static_cast<uint16_t>(g_cuts_estop + 1U);
    }
}

void sendEstop()
{
    wire::EstopPayload p{static_cast<uint8_t>(wire::EstopReason::ThermalFault), static_cast<uint8_t>(wire::EstopSource::Tool)};
    uint8_t buf[wire::MAX_PAYLOAD];
    wire::pack(p, buf);
    if (can_driver::send(wire::raw(wire::Id::Estop), buf, sizeof(p))) {
        ++g_estop_tx;
    }
}

void sendStatus()
{
    wire::StatusFs s{};
    s.estop_rx = g_estop_rx;
    s.cuts_estop = g_cuts_estop;
    s.cuts_timeout = g_cuts_timeout;
    s.heater_on = g_heater_on ? 1U : 0U;
    s.estop_tx = g_estop_tx;
    uint8_t buf[wire::MAX_PAYLOAD];
    wire::pack(s, buf);
    (void)can_driver::send(wire::raw(wire::Id::StatusFs), buf, sizeof(s));
}

}  // namespace

namespace modes {

void runFailsafe()
{
    RCC->IOPENR |= RCC_IOPENR_GPIOBEN;
    makeOutput(GPIOB, 13);
    makeOutput(GPIOB, 3);
    makeOutput(GPIOB, MARKER_SHIFT);
    heaterOff();
    markerLow();
    if (!can_driver::init(onRx)) {
        board::fatalBlink(250);
    }
    can_driver::setEstopHook(onEstop);
    g_cut_us = board::nowUs() - REARM_US;  // armed as soon as the link is seen

    uint32_t next_status_us = board::nowUs() + 1'000'000U;
    for (;;) {
        board::kickWatchdog();
        can_driver::serviceBusOff(can_link::L1_BUS_OFF_RECOVERY_DELAY_MS);
        const uint32_t now = board::nowUs();

        if (g_heater_on && static_cast<int32_t>(now - g_last_rx_us) >= static_cast<int32_t>(TIMEOUT_US)) {
            cut(now);
            g_cuts_timeout = static_cast<uint16_t>(g_cuts_timeout + 1U);
        }
        // Test only: undo a cut after REARM_US when the link is up, so that the cycle goes on.
        if (!g_heater_on && static_cast<int32_t>(now - g_cut_us) >= static_cast<int32_t>(REARM_US) &&
            static_cast<uint32_t>(now - g_last_rx_us) < LINK_FRESH_US) {
            markerLow();
            heaterOn();
        }
        if (g_seq_new) {
            g_seq_new = false;
            if (g_heater_on && (g_seq % can_link::FS_CYCLE_SYNCS) == can_link::FS_TOOL_ESTOP_SEQ) {
                cut(board::nowUs());
                sendEstop();
            }
        }
        if (static_cast<int32_t>(now - next_status_us) >= 0) {
            next_status_us += 1'000'000U;
            sendStatus();
        }
    }
}

}  // namespace modes

#else

namespace modes {
void runFailsafe()
{
    for (;;) {
    }
}
}  // namespace modes

#endif
