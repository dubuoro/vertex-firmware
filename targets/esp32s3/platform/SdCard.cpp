#include "SdCard.hpp"

#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "esp_heap_caps.h"
#include "esp_vfs_fat.h"

#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "sdmmc_cmd.h"

namespace vertex::platform
{
namespace
{

constexpr char MOUNT[] = "/sd";
constexpr UBaseType_t PRIORITY = 5; // below the motion task

} // namespace

core::Status SdCard::init()
{
    requests_ = xQueueCreate(1, sizeof(Request));
    ahead_ = xStreamBufferCreate(AHEAD, 1);
    block_ = static_cast<char*>(heap_caps_malloc(BLOCK, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    if (requests_ == nullptr || ahead_ == nullptr || block_ == nullptr) {
        return core::Status::IoError;
    }

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    spi_bus_config_t bus{};
    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    esp_vfs_fat_mount_config_t mount{};
#pragma GCC diagnostic pop
    host.slot = SPI2_HOST;
    host.max_freq_khz = SDMMC_FREQ_DEFAULT; // 20 MHz, as measured (#23)
    bus.sclk_io_num = 39;
    bus.miso_io_num = 40;
    bus.mosi_io_num = 41;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = static_cast<int>(BLOCK);
    slot.gpio_cs = GPIO_NUM_42;
    slot.host_id = SPI2_HOST;
    mount.format_if_mount_failed = false;
    mount.max_files = 4; // the job, the upload and what FatFS opens for them

    sdmmc_card_t* card = nullptr;
    if (spi_bus_initialize(SPI2_HOST, &bus, SDSPI_DEFAULT_DMA) == ESP_OK) {
        // A card that stopped answering took CMD0 again after a reset (#305): a new try may do.
        while (!mounted_ && tries_ < TRIES) {
            if (tries_++ > 0) {
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            mounted_ = esp_vfs_fat_sdspi_mount(MOUNT, &host, &slot, &mount, &card) == ESP_OK;
        }
    }

    // The task runs with no card too: it answers every request with a failure.
    const bool reading =
        xTaskCreatePinnedToCore(task, "sd", STACK, this, PRIORITY, nullptr, 1) == pdPASS;
    return mounted_ && reading ? core::Status::Ok : core::Status::IoError;
}

void SdCard::ask(const char* path)
{
    Request request{};
    request.generation = ++wanted_;
    std::snprintf(request.path, sizeof request.path, "%s%s%s", MOUNT, path[0] == '/' ? "" : "/",
                  path);
    if (path[0] == '\0') {
        request.path[0] = '\0';
    }
    if (requests_ != nullptr) {
        (void)xQueueOverwrite(requests_, &request);
    }
}

void SdCard::open(const char* path)
{
    ask(path);
    opened_ = wanted_;
}

void SdCard::close()
{
    ask("");
}

hal::IJobFile::Read SdCard::read(char* out, size_t capacity, size_t& got)
{
    got = 0;
    if (ahead_ == nullptr || block_ == nullptr) {
        return Read::Error;
    }
    // Until the reader has taken the last request, the buffer holds the file before.
    if (served_.load(std::memory_order_acquire) != wanted_) {
        return Read::Wait;
    }
    // The end first: bytes put in before it was set are then seen by the receive.
    const End end = end_.load(std::memory_order_acquire);
    got = xStreamBufferReceive(ahead_, out, capacity, 0);
    if (got > 0) {
        return Read::Data;
    }
    return end == End::Done ? Read::End : (end == End::Failed ? Read::Error : Read::Wait);
}

void SdCard::task(void* self)
{
    static_cast<SdCard*>(self)->run();
}

void SdCard::run()
{
    int file = -1;
    size_t pending = 0; // of block_, not yet in the stream buffer
    size_t sent = 0;
    Request request{};
    for (;;) {
        const bool reading = file >= 0 || sent < pending;
        if (xQueueReceive(requests_, &request, reading ? 0 : portMAX_DELAY) == pdTRUE) {
            if (file >= 0) {
                (void)::close(file);
                file = -1;
            }
            pending = 0;
            sent = 0;
            // The state task reads nothing until served_ says so: the reset is safe.
            (void)xStreamBufferReset(ahead_);
            End end = End::No;
            if (request.path[0] != '\0') {
                file = mounted_ ? ::open(request.path, O_RDONLY) : -1;
                end = file >= 0 ? End::No : End::Failed;
                struct stat info{};
                if (file >= 0 && ::fstat(file, &info) == 0) {
                    size_.store(static_cast<uint32_t>(info.st_size), std::memory_order_relaxed);
                    sized_.store(request.generation, std::memory_order_release);
                }
            }
            end_.store(end, std::memory_order_release);
            served_.store(request.generation, std::memory_order_release);
            continue;
        }
        if (sent < pending) {
            // A full buffer is waited for a while, then the requests are looked at again.
            sent += xStreamBufferSend(ahead_, block_ + sent, pending - sent, pdMS_TO_TICKS(10));
            continue;
        }
        if (file < 0) {
            continue;
        }
        const ssize_t got = ::read(file, block_, BLOCK);
        if (got > 0) {
            pending = static_cast<size_t>(got);
            sent = 0;
            continue;
        }
        end_.store(got == 0 ? End::Done : End::Failed, std::memory_order_release);
        (void)::close(file);
        file = -1;
    }
}

} // namespace vertex::platform
