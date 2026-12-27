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
    // Takes the buffer of the writes; at boot.
    [[nodiscard]] core::Status init();

    core::Status openDir(const char* path) override;
    bool nextEntry(hal::CardEntry& out) override;
    void closeDir() override;
    core::Status makeDir(const char* path) override;
    core::Status create() override;
    core::Status write(const uint8_t* data, size_t length) override;
    core::Status commit(const char* path) override;
    void discard() override;
    core::Status space(uint64_t& total, uint64_t& free) override;

  private:
    // Two clusters of a card of 4 KB, in DMA memory: small writes are slow on a card.
    static constexpr size_t BLOCK = 4096;
    static constexpr size_t PATH = 360; // the folder listed and a name of a card

    bool flush();

    DIR* dir_ = nullptr;
    char listed_[PATH] = {}; // the folder of dir_
    int file_ = -1;          // the temporary file
    uint8_t* block_ = nullptr;
    size_t held_ = 0; // bytes of block_ not yet written
};

} // namespace vertex::platform
