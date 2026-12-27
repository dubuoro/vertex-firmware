#pragma once

#include <cstddef>
#include <cstdint>

namespace vertex::hal
{

// The file of the card that a job reads, from start to end. Contract: no call blocks, so the card
// is read by a task of the implementation. A file that cannot be opened reads as a failure.
class IJobFile
{
  public:
    enum class Read : uint8_t {
        Data,  // `got` bytes, at least one
        Wait,  // nothing buffered yet
        End,   // all of the file was taken
        Error, // the card or the file failed
    };

    // Starts to read `path`, from the root of the card; closes what was open.
    virtual void open(const char* path) = 0;
    virtual Read read(char* out, size_t capacity, size_t& got) = 0;
    virtual void close() = 0;
    // Bytes of the file opened last, kept after close(); 0 until known.
    virtual uint32_t size() const = 0;

  protected:
    ~IJobFile() = default;
};

} // namespace vertex::hal
