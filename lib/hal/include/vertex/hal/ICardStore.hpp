#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/Status.hpp"

namespace vertex::hal
{

struct CardEntry
{
    char name[96];
    uint32_t size;
    uint32_t modified; // seconds, as the card holds it
    bool folder;
};

// The folders and files of the card, and the one file being written. Contract: every call may
// block, so it is made from one task that may wait. Paths are from the root of the card, "" being
// the root itself.
class ICardStore
{
  public:
    virtual core::Status openDir(const char* path) = 0;
    // False when there is no further entry. A name that does not fit is passed over.
    virtual bool nextEntry(CardEntry& out) = 0;
    virtual void closeDir() = 0;
    virtual core::Status makeDir(const char* path) = 0;
    // Starts the temporary file, over one that was left.
    virtual core::Status create() = 0;
    virtual core::Status write(const uint8_t* data, size_t length) = 0;
    // Closes it and gives it the name `path`, in place of a file of that name. Fails over a
    // folder.
    virtual core::Status commit(const char* path) = 0;
    // Removes it; does nothing when there is none.
    virtual void discard() = 0;
    virtual core::Status space(uint64_t& total, uint64_t& free) = 0;

  protected:
    ~ICardStore() = default;
};

} // namespace vertex::hal
