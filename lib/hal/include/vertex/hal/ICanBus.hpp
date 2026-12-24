#pragma once

#include <array>
#include <cstdint>

#include "vertex/core/Status.hpp"

namespace vertex::hal
{

// A classic CAN 2.0B frame: the TWAI of the main board has no FD, so the toolhead's FDCAN runs
// classic too (hardware §1.3).
struct CanFrame
{
    uint32_t id = 0; // 11-bit standard identifier
    uint8_t dlc = 0; // 0 to 8
    std::array<uint8_t, 8> data{};
    uint32_t rx_tick = 0;  // of a frame received: see the contract below
    bool stamp_tx = false; // of a frame to send: keep the tick of its transmit-done
};

enum class CanBusState : uint8_t {
    Active,
    Passive,
    BusOff,
};

// Contract: neither call blocks. send() queues the frame and returns Status::TxFull when it cannot
// take it now and Status::BusOff while bus-off. An accepted frame is sent, except that the one on
// the wire at a bus-off may be lost without a report: a sender that must deliver sends it again.
// receive() takes the oldest frame, or returns false when there is none. recover() starts to leave
// bus-off: state() reads BusOff until the controller is back. From any other state, or while a
// recovery runs, it does nothing. A dlc above 8 is a programmer error and asserts.
// droppedFrames() counts the frames received since boot that the receive ring refused.
// rx_tick is the low 32 bits of the local tick at the reception, 0 on a board that does not stamp.
// takeTxTick() gives, once, that of the transmit-done of the last frame sent with stamp_tx; false
// when there is none, a bus-off having lost the frame or the board not stamping.
class ICanBus
{
  public:
    [[nodiscard]] virtual core::Status send(const CanFrame& frame) = 0;
    [[nodiscard]] virtual bool receive(CanFrame& out) = 0;
    virtual CanBusState state() const = 0;
    [[nodiscard]] virtual core::Status recover() = 0;
    virtual uint32_t droppedFrames() const = 0;
    [[nodiscard]] virtual bool takeTxTick(uint32_t& tick) = 0;

  protected:
    ~ICanBus() = default;
};

} // namespace vertex::hal
