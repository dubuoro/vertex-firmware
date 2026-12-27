#include "vertex/web/Catalog.hpp"

#include <cstring>
#include <initializer_list>

namespace vertex::web
{

namespace
{

// How much of `path` is `start`, whatever the case: its length, or 0 when it does not start so.
size_t startsWith(const char* path, const char* start)
{
    size_t i = 0;
    for (; start[i] != '\0'; ++i) {
        if (foldCase(path[i]) != foldCase(start[i])) {
            return 0;
        }
    }
    return i;
}

bool isGcode(const char* path)
{
    const char* end = std::strrchr(path, '.');
    if (end == nullptr) {
        return false;
    }
    for (const char* known : {".gcode", ".gco", ".g"}) {
        const size_t length = startsWith(end, known);
        if (length != 0 && end[length] == '\0') {
            return true;
        }
    }
    return false;
}

} // namespace

void Catalog::begin(CatalogEntry* entries, uint8_t* piece, size_t size)
{
    entries_ = entries;
    piece_ = piece;
    piece_size_ = size;
    count_ = 0;
}

CatalogEntry* Catalog::enter(const char* path, uint32_t size, uint32_t modified)
{
    const size_t length = std::strlen(path);
    if (entries_ == nullptr || !isGcode(path) || length >= sizeof entries_->path) {
        return nullptr;
    }
    CatalogEntry* entry = nullptr;
    for (size_t i = 0; i < count_ && entry == nullptr; ++i) {
        entry = std::strcmp(entries_[i].path, path) == 0 ? &entries_[i] : nullptr;
    }
    if (entry != nullptr && entry->size == size && entry->modified == modified) {
        return entry;
    }
    if (entry == nullptr) {
        if (count_ == CAPACITY) {
            return nullptr;
        }
        entry = &entries_[count_++];
    }
    *entry = {};
    std::memcpy(entry->path, path, length + 1);
    entry->size = size;
    entry->modified = modified;
    entry->id = next_id_++;
    return entry;
}

const CatalogEntry* Catalog::byId(uint32_t id) const
{
    for (size_t i = 0; i < count_; ++i) {
        if (entries_[i].id == id) {
            return &entries_[i];
        }
    }
    return nullptr;
}

void Catalog::drop(const char* path)
{
    for (size_t i = 0; i < count_;) {
        const size_t length = startsWith(entries_[i].path, path);
        const char end = entries_[i].path[length];
        if (length != 0 && (end == '\0' || end == '/')) {
            entries_[i] = entries_[--count_];
        } else {
            ++i;
        }
    }
}

void Catalog::move(const char* from, const char* to)
{
    const size_t start = std::strlen(to);
    for (size_t i = 0; i < count_;) {
        char* path = entries_[i].path;
        const size_t length = startsWith(path, from);
        if (length == 0 || (path[length] != '\0' && path[length] != '/')) {
            ++i;
            continue;
        }
        const size_t rest = std::strlen(path + length) + 1;
        if (start + rest > sizeof entries_[i].path) {
            entries_[i] = entries_[--count_];
            continue;
        }
        std::memmove(path + start, path + length, rest);
        std::memcpy(path, to, start);
        ++i;
    }
}

CatalogEntry* Catalog::unknown()
{
    for (size_t i = 0; i < count_; ++i) {
        if (!entries_[i].known) {
            return &entries_[i];
        }
    }
    return nullptr;
}

bool Catalog::read(hal::ICardStore& card, CatalogEntry& entry)
{
    if (!readMetadata(card, entry.path, entry.size, piece_, piece_size_, entry.data)) {
        entry = entries_[--count_];
        return false;
    }
    entry.known = true;
    return true;
}

} // namespace vertex::web
