#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"

#include "vertex/core/Status.hpp"
#include "vertex/hal/IJobFile.hpp"

namespace vertex::platform
{

// The SD card on SPI2 (hardware §1.1) as the file of a job. A task on core 1 reads it ahead into a
// stream buffer, so the state task never waits for the card. One instance.
class SdCard final : public hal::IJobFile
{
  public:
    // Mounts the card and starts the reader, with all the memory either takes from the heap.
    // IoError with no card or one that does not mount: every file then reads as a failure, and a
    // restart tries again. Blocks: at boot only.
    [[nodiscard]] core::Status init();

    // Mounts tried by init.
    uint8_t tries() const { return tries_; }

    void open(const char* path) override;
    Read read(char* out, size_t capacity, size_t& got) override;
    void close() override;
    // 0 until the reader has the size of the file asked for last, never that of the one before.
    uint32_t size() const override
    {
        return sized_.load(std::memory_order_acquire) == opened_
                   ? size_.load(std::memory_order_relaxed)
                   : 0;
    }

  private:
    // Reads 6 ms at the longest (#23), so this is well ahead of a print. Internal RAM, which has
    // little to spare (resources §3).
    static constexpr size_t AHEAD = 4096;
    static constexpr size_t BLOCK = 2048;
    static constexpr uint32_t STACK = 4096;
    static constexpr size_t PATH = 104; // the mount point and a path of a line
    static constexpr uint8_t TRIES = 3;

    enum class End : uint8_t { No, Done, Failed };
    struct Request
    {
        uint32_t generation;
        char path[PATH]; // empty: close
    };

    static void task(void* self);
    void run();
    void ask(const char* path);

    bool mounted_ = false;
    uint8_t tries_ = 0;
    uint32_t wanted_ = 0;             // state task alone
    std::atomic<uint32_t> served_{0}; // the request the stream buffer holds the bytes of
    std::atomic<End> end_{End::No};   // of that request
    uint32_t opened_ = 0;             // request of the last open, state task alone
    std::atomic<uint32_t> sized_{0};  // the request size_ is of
    std::atomic<uint32_t> size_{0};
    QueueHandle_t requests_ = nullptr; // one place: a newer request replaces one not taken
    StreamBufferHandle_t ahead_ = nullptr;

    char* block_ = nullptr; // of the reader task, DMA-capable
};

} // namespace vertex::platform
