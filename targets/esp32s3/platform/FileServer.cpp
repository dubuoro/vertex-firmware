#include "FileServer.hpp"

#include <cstdint>

#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "vertex/web/Files.hpp"

namespace vertex::platform
{
namespace
{

constexpr uint16_t PORT = 80;
constexpr uint16_t CONTROL_PORT = 32769; // the server of the API has the default, 32768

esp_err_t onGet(httpd_req_t* request)
{
    const web::Files& files = *static_cast<const web::Files*>(request->user_ctx);
    web::File file{};
    if (!files.find(request->uri, file)) {
        return httpd_resp_send_404(request);
    }
    // The name of an asset changes with its content; any other file is asked for again.
    const char* cache = file.immutable ? "public, max-age=31536000, immutable" : "no-cache";
    if (httpd_resp_set_type(request, file.type) != ESP_OK ||
        httpd_resp_set_hdr(request, "Content-Encoding", "gzip") != ESP_OK ||
        httpd_resp_set_hdr(request, "Cache-Control", cache) != ESP_OK) {
        return ESP_FAIL;
    }
    return httpd_resp_send(request, reinterpret_cast<const char*>(file.data),
                           static_cast<ssize_t>(file.size));
}

} // namespace

core::Status startFileServer()
{
    static web::Files files;
    const esp_partition_t* part =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "www");
    const void* image = nullptr;
    esp_partition_mmap_handle_t mapping = 0; // never unmapped
    if (part != nullptr && esp_partition_mmap(part, 0, part->size, ESP_PARTITION_MMAP_DATA, &image,
                                              &mapping) == ESP_OK) {
        (void)files.open(static_cast<const uint8_t*>(image), part->size);
    }

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
#pragma GCC diagnostic pop
    config.server_port = PORT;
    config.ctrl_port = CONTROL_PORT;
    config.core_id = 0;
    config.task_priority = static_cast<unsigned>(uxTaskPriorityGet(nullptr));
    config.task_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT; // this task writes no flash
    config.max_open_sockets = 4; // a browser opens a few at a time and they are kept
    config.lru_purge_enable = true;
    config.uri_match_fn = httpd_uri_match_wildcard;

    httpd_uri_t get{};
    get.uri = "/*";
    get.method = HTTP_GET;
    get.handler = onGet;
    get.user_ctx = &files;

    httpd_handle_t server = nullptr;
    const bool started = httpd_start(&server, &config) == ESP_OK &&
                         httpd_register_uri_handler(server, &get) == ESP_OK;
    return started ? core::Status::Ok : core::Status::IoError;
}

} // namespace vertex::platform
