#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/FlashInterlock.hpp"
#include "vertex/hal/IFlash.hpp"

namespace vertex::storage
{

// The one way to write flash (ADR 0014). It holds the interlock for one operation only: a longer
// job is a series of calls, and a move may start between two of them. Status::Rejected means motion
// holds the lock; the caller repeats later.
class FlashGate
{
  public:
    FlashGate(hal::IFlash& flash, core::FlashInterlock& interlock)
        : flash_(flash), interlock_(interlock)
    {
    }

    [[nodiscard]] core::Status erase(uint32_t sector)
    {
        const core::Status claimed = interlock_.claimFlash();
        if (claimed != core::Status::Ok) {
            return claimed;
        }
        const core::Status done = flash_.erase(sector);
        interlock_.releaseFlash();
        return done;
    }

    [[nodiscard]] core::Status write(uint32_t offset, const uint8_t* data, size_t size)
    {
        if (size > hal::FLASH_SECTOR_BYTES) {
            return core::Status::Rejected; // one operation is at most a sector
        }
        const core::Status claimed = interlock_.claimFlash();
        if (claimed != core::Status::Ok) {
            return claimed;
        }
        const core::Status done = flash_.write(offset, data, size);
        interlock_.releaseFlash();
        return done;
    }

  private:
    hal::IFlash& flash_;
    core::FlashInterlock& interlock_;
};

} // namespace vertex::storage
