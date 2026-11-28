#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/Status.hpp"

namespace vertex::hal
{

// The single-wire UART of the stepper drivers, as bytes. The TMC2209 protocol (datagrams, CRC,
// registers) is `proto::Tmc2209`, the same on both boards; this only moves the bytes.
// Contract: transfer() sends `request_length` bytes, discards the echo of them if the wiring has
// one (the main board's TX and RX share the line, the toolhead's half-duplex UART has none), and
// reads `reply_length` bytes into `reply`. `reply_length` 0 is a write: nothing is read. Returns
// Status::IoError if the reply does not arrive in full within the platform's timeout, or if there
// is an echo and it is missing or differs from the request. One transfer at a time. It may block,
// so it is not for the motion path.
class IDriverBus
{
  public:
    [[nodiscard]] virtual core::Status transfer(const uint8_t* request, size_t request_length,
                                                uint8_t* reply, size_t reply_length) = 0;

  protected:
    ~IDriverBus() = default;
};

} // namespace vertex::hal
