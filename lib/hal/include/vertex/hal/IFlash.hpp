#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/Status.hpp"

namespace vertex::hal
{

constexpr size_t FLASH_SECTOR_BYTES = 4096;

// Writable flash of the main board (storage §3). Contract: erase() erases the sector `sector` and
// write() programs `size` bytes, at most FLASH_SECTOR_BYTES and inside one sector, at `offset` from
// the start of the writable area; both return Status::IoError if the access fails. Either suspends
// both cores for its duration, so neither is for the motion path, and neither is called except
// through storage::FlashGate (ADR 0014).
class IFlash
{
  public:
    [[nodiscard]] virtual core::Status erase(uint32_t sector) = 0;
    [[nodiscard]] virtual core::Status write(uint32_t offset, const uint8_t* data, size_t size) = 0;

  protected:
    ~IFlash() = default;
};

} // namespace vertex::hal
