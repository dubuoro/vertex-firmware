#pragma once

#include <cstddef>
#include <cstdint>
#include <dirent.h>

#include "vertex/hal/ICardStore.hpp"

namespace vertex::platform
{

// The folders and files of the card that SdCard mounted, over the files of ESP-IDF. Of one task.
// With no card every call fails.
class CardStore final : public hal::ICardStore
{
  public:
    // Takes the buffer of the writes and reads; at boot.
    [[nodiscard]] core::Status init();

    core::Status openDir(const char* path) override;
    bool nextEntry(hal::CardEntry& out) override;
    core::Status closeDir() override;
    core::Status makeDir(const char* path) override;
    core::Status find(const char* path, hal::CardEntry& out) override;
    core::Status remove(const char* path) override;
    core::Status rename(const char* from, const char* to) override;
    core::Status create() override;
    core::Status write(const uint8_t* data, size_t length) override;
    core::Status commit(const char* path) override;
    core::Status save(const char* path, const char* temporary, const uint8_t* data,
                      size_t length) override;
    void discard() override;
    core::Status readAt(const char* path, uint32_t offset, uint8_t* out, size_t capacity,
                        size_t& got) override;
    core::Status openFile(const char* path, uint32_t& size) override;
    core::Status readFile(uint8_t* out, size_t capacity, size_t& got) override;
    void closeFile() override;
    core::Status space(uint64_t& total, uint64_t& free) override;

  private:
    // Two clusters of a card of 4 KB, in DMA memory: small writes are slow on a card. A read uses
    // it too: during an upload readAt() writes first what it holds, and readFile() is not called.
    static constexpr size_t BLOCK = 4096;
    static constexpr size_t PATH = 360; // the folder listed and a name of a card

    bool flush();

    DIR* dir_ = nullptr;
    char listed_[PATH] = {}; // the folder of dir_
    bool failed_ = false;    // a read of dir_
    int file_ = -1;          // the temporary file
    int read_ = -1;          // the file of openFile()
    uint8_t* block_ = nullptr;
    size_t held_ = 0; // bytes of block_ not yet written
};

} // namespace vertex::platform
