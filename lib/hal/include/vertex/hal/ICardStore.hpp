#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/Status.hpp"

namespace vertex::hal
{

struct CardEntry
{
    char name[256];
    uint32_t size;
    uint32_t modified; // seconds, as the card holds it
    bool folder;
};

// The folders and files of the card, the one file being written and the one being read. Contract:
// every call may block, so it is made from one task that may wait. Paths are from the root of the
// card, "" being the root itself.
class ICardStore
{
  public:
    virtual core::Status openDir(const char* path) = 0;
    // False when there is no further entry, or none can be read: closeDir() tells which. A name
    // that does not fit is passed over.
    virtual bool nextEntry(CardEntry& out) = 0;
    // IoError when a read of the folder failed: the entries given are not all of them.
    virtual core::Status closeDir() = 0;
    virtual core::Status makeDir(const char* path) = 0;
    // What is at `path`, without its name; fails when nothing is.
    virtual core::Status find(const char* path, CardEntry& out) = 0;
    // A file, or a folder that is empty. Fails on a file that is open.
    virtual core::Status remove(const char* path) = 0;
    // Fails when `to` is there, unless it is `from` in another case. A folder must not go into
    // itself: the card does not check it.
    virtual core::Status rename(const char* from, const char* to) = 0;
    // Starts the temporary file, over one that was left.
    virtual core::Status create() = 0;
    virtual core::Status write(const uint8_t* data, size_t length) = 0;
    // Closes it and gives it the name `path`, in place of a file of that name. Fails over a
    // folder.
    virtual core::Status commit(const char* path) = 0;
    // A whole file in place of one, through a temporary of its own: an upload may be under way.
    // A cut can leave the new one whole under `temporary` alone.
    virtual core::Status save(const char* path, const char* temporary, const uint8_t* data,
                              size_t length) = 0;
    // Removes it; does nothing when there is none.
    virtual void discard() = 0;
    // A part of any file, whatever else is open. `got` is 0 at its end.
    virtual core::Status readAt(const char* path, uint32_t offset, uint8_t* out, size_t capacity,
                                size_t& got) = 0;
    // Opens a file to be read, in place of the one that was.
    virtual core::Status openFile(const char* path, uint32_t& size) = 0;
    // `got` is 0 at the end of the file.
    virtual core::Status readFile(uint8_t* out, size_t capacity, size_t& got) = 0;
    virtual void closeFile() = 0;
    virtual core::Status space(uint64_t& total, uint64_t& free) = 0;

  protected:
    ~ICardStore() = default;
};

} // namespace vertex::hal
