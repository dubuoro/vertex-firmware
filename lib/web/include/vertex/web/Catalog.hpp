#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/gcode/Parser.hpp"
#include "vertex/hal/ICardStore.hpp"
#include "vertex/web/Metadata.hpp"

namespace vertex::web
{

// A letter without its case, which FAT takes no notice of. ASCII alone.
constexpr char foldCase(char c)
{
    return c >= 'A' && c <= 'Z' ? static_cast<char>(c + 32) : c;
}

struct CatalogEntry
{
    char path[gcode::PATH_CAPACITY];
    uint32_t size;
    uint32_t modified;
    uint32_t id; // of this content of the file, never given twice in a boot
    bool known;  // `data` was read
    Metadata data;
};

// What the slicer says of the files of the card, kept so that a list opens none of them. Of the
// task of the card alone.
class Catalog
{
  public:
    static constexpr size_t CAPACITY = 512;

    // Its memory, taken at boot: CAPACITY entries, and `size` bytes at `piece` that are used only
    // while a file is read. Without it nothing is kept.
    void begin(CatalogEntry* entries, uint8_t* piece, size_t size);

    // The entry of a G-code file that is there, not known when it is new or not as it was. Null for
    // another file, or with no room.
    CatalogEntry* enter(const char* path, uint32_t size, uint32_t modified);
    const CatalogEntry* byId(uint32_t id) const;
    // Forgets a file, or all that is in a folder.
    void drop(const char* path);
    // A file or a folder has another name. Its pictures keep theirs, which the clients hold.
    void move(const char* from, const char* to);
    // One that was not read; null when there is none.
    CatalogEntry* unknown();
    // Reads the file of an entry. False when the card fails: the entry is gone then, and the next
    // list enters it again.
    bool read(hal::ICardStore& card, CatalogEntry& entry);

  private:
    CatalogEntry* entries_ = nullptr;
    uint8_t* piece_ = nullptr;
    size_t piece_size_ = 0;
    size_t count_ = 0;
    uint32_t next_id_ = 1;
};

} // namespace vertex::web
