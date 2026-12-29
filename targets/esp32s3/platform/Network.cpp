#include "Network.hpp"

#if __has_include("net_secrets.hpp")

#    include <atomic>
#    include <cstdio>
#    include <cstdlib>
#    include <cstring>
#    include <ctime>

#    include "esp_attr.h"
#    include "esp_event.h"
#    include "esp_log.h"
#    include "esp_netif.h"
#    include "esp_netif_sntp.h"
#    include "esp_wifi.h"

#    include "net_secrets.hpp"
#    include "nvs_flash.h"
#    include "vertex/core/BootGuard.hpp"
#    include "vertex/core/Rejoin.hpp"

namespace vertex::platform
{
namespace
{

// Written by the event task, kept for the server task.
std::atomic<uint32_t> own_address{0};
// Written at boot, before anything reads it.
bool station_started = false;
// Written by the event task, read and cleared by the state task.
std::atomic<uint32_t> joined_address{0};
std::atomic<bool> lost{false};
std::atomic<uint8_t> lost_reason{0}; // wifi_err_reason_t of the last failure
// The state task alone.
core::Rejoin rejoin;
// Written by startNetwork() and read by the same task.
bool storage_failed = false;
// Kept by a reset: set while the radio starts.
RTC_NOINIT_ATTR uint32_t start_mark;

void onEvent(void*, esp_event_base_t base, int32_t id, void* data)
{
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const auto& event = *static_cast<const ip_event_got_ip_t*>(data);
        joined_address.store(event.ip_info.ip.addr, std::memory_order_relaxed);
        own_address.store(event.ip_info.ip.addr, std::memory_order_relaxed);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const auto& event = *static_cast<const wifi_event_sta_disconnected_t*>(data);
        lost_reason.store(event.reason, std::memory_order_relaxed);
        lost.store(true, std::memory_order_relaxed);
    }
}

// The partition holds the radio calibration only, so one of another format is erased. At boot,
// with the machine stopped.
esp_err_t startStorage()
{
    const esp_err_t result = nvs_flash_init();
    if (result != ESP_ERR_NVS_NO_FREE_PAGES && result != ESP_ERR_NVS_NEW_VERSION_FOUND) {
        return result;
    }
    const esp_err_t erased = nvs_flash_erase();
    return erased == ESP_OK ? nvs_flash_init() : erased;
}

bool startStation()
{
    if (esp_netif_init() != ESP_OK || esp_event_loop_create_default() != ESP_OK ||
        esp_netif_create_default_wifi_sta() == nullptr) {
        return false;
    }
#    pragma GCC diagnostic push
#    pragma GCC diagnostic ignored "-Wmissing-field-initializers"
    const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
#    pragma GCC diagnostic pop
    wifi_config_t config{};
    static_assert(sizeof WIFI_SSID <= sizeof config.sta.ssid);
    static_assert(sizeof WIFI_PASSWORD <= sizeof config.sta.password);
    std::memcpy(config.sta.ssid, WIFI_SSID, sizeof WIFI_SSID);
    std::memcpy(config.sta.password, WIFI_PASSWORD, sizeof WIFI_PASSWORD);
    // Power save off, as in the phase 0 measurements of the step stream under Wi-Fi load.
    return esp_wifi_init(&init) == ESP_OK &&
           esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, onEvent, nullptr) == ESP_OK &&
           esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, onEvent, nullptr) == ESP_OK &&
           esp_wifi_set_mode(WIFI_MODE_STA) == ESP_OK &&
           esp_wifi_set_config(WIFI_IF_STA, &config) == ESP_OK && esp_wifi_start() == ESP_OK &&
           esp_wifi_set_ps(WIFI_PS_NONE) == ESP_OK && esp_wifi_connect() == ESP_OK;
}

// The clock of the dates of the files, alone: the machine runs on its ticks (time.md). Without an
// answer it stays wrong and nothing waits for it.
void startClock()
{
    // FAT holds local time, and so does what a PC wrote to the card. UTC-3, with no summer time.
    (void)setenv("TZ", "<-03>3", 1);
    tzset();
    esp_sntp_config_t config = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    config.wait_for_sync = false;
    (void)esp_netif_sntp_init(&config);
}

} // namespace

core::Status startNetwork()
{
    if (!core::enterGuarded(start_mark)) {
        return core::Status::Rejected;
    }
    // The logs share the port of the console, and a line of theirs can cut an answer in two.
    esp_log_level_set("*", ESP_LOG_ERROR);
    // A storage that failed is not fatal: the radio then calibrates in full and stores nothing.
    storage_failed = startStorage() != ESP_OK;
    const bool started = startStation();
    core::leaveGuarded(start_mark);
    station_started = started;
    if (started) {
        startClock();
    }
    return started ? core::Status::Ok : core::Status::IoError;
}

bool networkStarted()
{
    return station_started;
}

uint32_t networkAddress()
{
    return own_address.load(std::memory_order_relaxed);
}

bool networkNotice(core::Tick now, char* line, size_t size)
{
    if (storage_failed) {
        storage_failed = false;
        std::snprintf(line, size, "net storage failed");
        return true;
    }
    const uint32_t address = joined_address.exchange(0, std::memory_order_relaxed);
    if (address != 0) {
        rejoin.joined();
        // In memory order, which is the order of the dotted form.
        uint8_t part[4];
        std::memcpy(part, &address, sizeof part);
        std::snprintf(line, size, "net %u.%u.%u.%u", part[0], part[1], part[2], part[3]);
        return true;
    }
    if (lost.exchange(false, std::memory_order_relaxed)) {
        const core::LinkNotice notice = rejoin.failed(now);
        if (notice != core::LinkNotice::None) {
            std::snprintf(line, size, "%s, reason %u",
                          notice == core::LinkNotice::Lost ? "net lost" : "net join failed",
                          static_cast<unsigned>(lost_reason.load(std::memory_order_relaxed)));
            return true;
        }
    }
    // The call only hands the request to the Wi-Fi task. A refusal is tried again with the next.
    if (rejoin.due(now)) {
        (void)esp_wifi_connect();
    }
    return false;
}

} // namespace vertex::platform

#else

namespace vertex::platform
{

core::Status startNetwork()
{
    return core::Status::Ok;
}

bool networkStarted()
{
    return false;
}

uint32_t networkAddress()
{
    return 0;
}

bool networkNotice(core::Tick, char*, size_t)
{
    return false;
}

} // namespace vertex::platform

#endif
