#pragma once

#include <cstddef>
#include <cstdint>

namespace vertex::web
{

struct File
{
    const uint8_t* data; // gzip
    size_t size;
    const char* type;
    bool immutable; // the name carries a hash of the content
};

// The files of the interface in the image of the `www` partition, as tools/pack_www.py writes it
// (ADR 0011). The image is not copied: it stays where `open` found it.
class Files
{
  public:
    // False for an image that is erased, cut or damaged in its index; `find` then finds nothing.
    bool open(const uint8_t* image, size_t size);

    // `path` is the target of a request. A route of the page, which has no extension, is the page.
    bool find(const char* path, File& out) const;

  private:
    bool lookUp(const char* path, size_t length, File& out) const;

    const uint8_t* image_ = nullptr;
    uint32_t count_ = 0;
};

} // namespace vertex::web
