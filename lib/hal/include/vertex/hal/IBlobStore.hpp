#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/Status.hpp"

namespace vertex::hal
{

// The two copies of the persisted configuration (storage §3), each in a sector of its own.
constexpr uint8_t BLOB_COPY_COUNT = 2;

// Contract: read() copies `size` bytes from the start of copy `copy` and returns Status::IoError
// if the access fails; a copy never written reads as erased flash (0xFF), which the caller's CRC
// rejects. It may block, so it is not for the motion path. A `copy` of BLOB_COPY_COUNT or more is
// a programmer error and asserts. Writing is not here: it goes through storage::FlashGate (ADR
// 0014).
class IBlobStore
{
  public:
    [[nodiscard]] virtual core::Status read(uint8_t copy, uint8_t* out, size_t size) = 0;

  protected:
    ~IBlobStore() = default;
};

} // namespace vertex::hal
