// Moonraker subset on the board (issue #27, plan 12 of experiment 3). Throwaway.
//
// What Mainsail needs to connect, show the temperatures and the position, send a console command and list the
// files, answered over /websocket with the values of the mock (moonraker_data.inc, generated from
// spikes/moonraker-subset/tools/mock_moonraker.py), so the cost on the board is measured against a client that
// is known to work. Mainsail itself is served by the PC; this server only answers the API, with CORS.
//
// A request is read in place (no JSON library: ESP-IDF 6 no longer ships cJSON, and the requests are the well
// formed JSON of Mainsail), the answer is text built in a std::string, and a subscribed client gets
// notify_status_update once a second from a task. Reading in place allocates nothing, so the RAM and the time of a
// request are a lower bound for a real JSON library. Every figure the issue asks for is printed by the statistics
// task: clients, free internal RAM, largest free block, frames, requests and the longest request.

#include "moonraker.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <esp_heap_caps.h>
#include <esp_partition.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "moonraker_data.inc"

namespace {

httpd_handle_t g_server = nullptr;
SemaphoreHandle_t g_lock = nullptr;

// The files of Mainsail, in the `www` partition as packed by tools/pack_www.py: gzipped one by one, an index of 128-byte
// entries, mapped into the address space (a read goes through the cache and does not stop the cores, unlike a flash
// operation).
struct WwwEntry {
    char path[84];
    char ctype[28];
    uint32_t offset;
    uint32_t size;
    uint32_t raw_size;
    uint32_t crc32;
};
static_assert(sizeof(WwwEntry) == 128, "the packed entry is 128 bytes");
const uint8_t* g_www = nullptr;
const WwwEntry* g_www_index = nullptr;
uint32_t g_www_count = 0;
volatile uint32_t g_static_files = 0;
volatile uint32_t g_static_bytes = 0;
volatile uint32_t g_static_max_us = 0;
volatile uint32_t g_static_404 = 0;

constexpr int MAX_SUB = 6;
int g_sub[MAX_SUB] = {-1, -1, -1, -1, -1, -1};

volatile uint32_t g_rpc = 0;
volatile uint32_t g_unknown = 0;
volatile uint32_t g_frames_out = 0;
volatile uint32_t g_send_errors = 0;
volatile uint32_t g_status_sent = 0;
volatile uint32_t g_max_rpc_us = 0;
volatile uint32_t g_bad_json = 0;
char g_last_unknown[48] = "";

void addSub(int fd)
{
    xSemaphoreTake(g_lock, portMAX_DELAY);
    bool have = false;
    for (int i = 0; i < MAX_SUB; ++i) {
        have = have || g_sub[i] == fd;
    }
    for (int i = 0; i < MAX_SUB && !have; ++i) {
        if (g_sub[i] < 0) {
            g_sub[i] = fd;
            have = true;
        }
    }
    xSemaphoreGive(g_lock);
}

double eventTime() { return static_cast<double>(esp_timer_get_time()) / 1e6; }

// A piece of the request text. A value is kept as written, so it can be repeated in an answer without decoding.
struct Span {
    const char* b = nullptr;
    const char* e = nullptr;
    bool has() const { return b != nullptr; }
    std::string text(const char* fallback) const { return b != nullptr ? std::string(b, static_cast<size_t>(e - b)) : std::string(fallback); }
};

const char* skipWs(const char* p, const char* end)
{
    while (p < end && (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t')) {
        ++p;
    }
    return p;
}

const char* skipString(const char* p, const char* end)  // p is at the opening quote
{
    ++p;
    while (p < end && *p != '"') {
        p += (*p == '\\') ? 2 : 1;
    }
    return p < end ? p + 1 : end;
}

const char* skipValue(const char* p, const char* end)
{
    p = skipWs(p, end);
    if (p >= end) {
        return end;
    }
    if (*p == '"') {
        return skipString(p, end);
    }
    if (*p == '{' || *p == '[') {
        int depth = 0;
        while (p < end) {
            if (*p == '"') {
                p = skipString(p, end);
                continue;
            }
            if (*p == '{' || *p == '[') {
                ++depth;
            } else if (*p == '}' || *p == ']') {
                if (--depth == 0) {
                    return p + 1;
                }
            }
            ++p;
        }
        return end;
    }
    while (p < end && *p != ',' && *p != '}' && *p != ']' && *p != ' ' && *p != '\n' && *p != '\r' && *p != '\t') {
        ++p;
    }
    return p;
}

// The value of `key` in the object `obj`, or an empty span.
Span member(Span obj, const char* key)
{
    if (!obj.has()) {
        return {};
    }
    const char* p = skipWs(obj.b, obj.e);
    if (p >= obj.e || *p != '{') {
        return {};
    }
    ++p;
    const size_t klen = std::strlen(key);
    for (;;) {
        p = skipWs(p, obj.e);
        if (p >= obj.e || *p != '"') {
            return {};
        }
        const char* ks = p + 1;
        p = skipString(p, obj.e);
        const char* ke = p - 1;
        p = skipWs(p, obj.e);
        if (p >= obj.e || *p != ':') {
            return {};
        }
        p = skipWs(p + 1, obj.e);
        const char* vs = p;
        p = skipValue(p, obj.e);
        if (static_cast<size_t>(ke - ks) == klen && std::memcmp(ks, key, klen) == 0) {
            return {vs, p};
        }
        p = skipWs(p, obj.e);
        if (p < obj.e && *p == ',') {
            ++p;
        }
    }
}

bool isString(Span v) { return v.has() && v.e - v.b >= 2 && *v.b == '"'; }

// The text of a string value without its quotes, as written (still escaped).
std::string rawInner(Span v) { return isString(v) ? std::string(v.b + 1, static_cast<size_t>(v.e - v.b - 2)) : std::string(); }

bool sendText(httpd_req_t* req, const std::string& text)
{
    httpd_ws_frame_t frame{};
    frame.type = HTTPD_WS_TYPE_TEXT;
    frame.payload = reinterpret_cast<uint8_t*>(const_cast<char*>(text.data()));
    frame.len = text.size();
    const bool ok = httpd_ws_send_frame(req, &frame) == ESP_OK;
    if (ok) {
        g_frames_out = g_frames_out + 1U;
    } else {
        g_send_errors = g_send_errors + 1U;
    }
    return ok;
}

// Builds the "result" text of a call. Returns false for an unknown method.
bool resultFor(httpd_req_t* req, const std::string& method, Span params, std::string* result, std::vector<std::string>* notes)
{
    for (const StaticRpc& r : STATIC_RPC) {
        if (method == r.method) {
            *result = r.result;
            return true;
        }
    }
    if (method == "printer.objects.query" || method == "printer.objects.subscribe") {
        char head[64];
        std::snprintf(head, sizeof head, "{\"eventtime\":%.3f,\"status\":", eventTime());
        *result = std::string(head) + STATUS_ALL + "}";
        if (method == "printer.objects.subscribe") {
            addSub(httpd_req_to_sockfd(req));
        }
        return true;
    }
    if (method == "printer.gcode.script") {
        *result = "\"ok\"";
        notes->push_back("{\"jsonrpc\":\"2.0\",\"method\":\"notify_gcode_response\",\"params\":[\"// vertex: command accepted: " +
                         rawInner(member(params, "script")) + "\"]}");
        return true;
    }
    if (method == "server.files.get_directory") {
        *result = rawInner(member(params, "path")).compare(0, 6, "gcodes") == 0 ? DIR_GCODES : DIR_EMPTY;
        return true;
    }
    if (method == "server.files.metadata") {
        *result = FILE_METADATA;
        return true;
    }
    if (method == "server.database.get_item" || method == "server.database.post_item") {
        *result = "{\"namespace\":" + member(params, "namespace").text("null") + ",\"key\":" + member(params, "key").text("null") +
                  ",\"value\":" + (method == "server.database.post_item" ? member(params, "value").text("{}") : std::string("{}")) + "}";
        return true;
    }
    return false;
}

// Returns true if the call has an answer (a call with no id is a notification and has none).
bool handleCall(httpd_req_t* req, Span call, std::string* answer, std::vector<std::string>* notes)
{
    const Span method = member(call, "method");
    const Span id = member(call, "id");
    if (!isString(method)) {
        return false;
    }
    g_rpc = g_rpc + 1U;
    const std::string name = rawInner(method);
    std::string result;
    const bool known = resultFor(req, name, member(call, "params"), &result, notes);
    if (!known) {
        g_unknown = g_unknown + 1U;
        std::snprintf(g_last_unknown, sizeof g_last_unknown, "%s", name.c_str());
    }
    if (!id.has()) {
        return false;
    }
    *answer = "{\"jsonrpc\":\"2.0\",";
    *answer += known ? "\"result\":" + result : std::string("\"error\":{\"code\":-32601,\"message\":\"Method not found\"}");
    *answer += ",\"id\":" + id.text("null") + "}";
    return true;
}

void handleText(httpd_req_t* req, const char* text, size_t len)
{
    const int64_t t0 = esp_timer_get_time();
    const char* end = text + len;
    const char* p = skipWs(text, end);
    if (p >= end || (*p != '{' && *p != '[')) {
        g_bad_json = g_bad_json + 1U;
        return;
    }
    // A JSON-RPC batch is an array, and so is its answer (Mainsail sends batches).
    const bool batch = *p == '[';
    std::string out = batch ? "[" : "";
    std::vector<std::string> notes;
    bool any = false;
    const char* q = batch ? skipWs(p + 1, end) : p;
    while (q < end && *q != ']') {
        const char* next = skipValue(q, end);
        std::string answer;
        if (handleCall(req, {q, next}, &answer, &notes)) {
            out += (batch && any ? "," : "") + answer;
            any = true;
        }
        if (!batch) {
            break;
        }
        q = skipWs(next, end);
        if (q < end && *q == ',') {
            q = skipWs(q + 1, end);
        }
    }
    if (batch) {
        out += "]";
    }
    if (any) {
        sendText(req, out);
    }
    for (const std::string& note : notes) {
        sendText(req, note);  // what the console shows arrives as a notification, after the result
    }
    const uint32_t us = static_cast<uint32_t>(esp_timer_get_time() - t0);
    if (us > g_max_rpc_us) {
        g_max_rpc_us = us;
    }
}

esp_err_t wsHandler(httpd_req_t* req)
{
    if (req->method == HTTP_GET) {
        return ESP_OK;  // the handshake; the frames come through here afterwards
    }
    httpd_ws_frame_t frame{};
    frame.type = HTTPD_WS_TYPE_TEXT;
    esp_err_t err = httpd_ws_recv_frame(req, &frame, 0);
    if (err != ESP_OK) {
        return err;
    }
    constexpr size_t MAX_REQUEST = 4096;
    if (frame.len == 0 || frame.len > MAX_REQUEST) {
        return ESP_ERR_INVALID_SIZE;
    }
    char* buf = static_cast<char*>(std::malloc(frame.len + 1));
    if (buf == nullptr) {
        return ESP_ERR_NO_MEM;
    }
    frame.payload = reinterpret_cast<uint8_t*>(buf);
    err = httpd_ws_recv_frame(req, &frame, frame.len);
    if (err == ESP_OK && frame.type == HTTPD_WS_TYPE_TEXT) {
        buf[frame.len] = 0;
        handleText(req, buf, frame.len);
    }
    std::free(buf);
    return err;
}

// The files of the interface; anything else is a 404 with CORS (Mainsail asks for files that need not exist).
esp_err_t wwwHandler(httpd_req_t* req)
{
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    char path[96];
    size_t n = 0;
    while (req->uri[n] != 0 && req->uri[n] != '?' && n < sizeof path - 1) {
        path[n] = req->uri[n];
        ++n;
    }
    path[n] = 0;
    if (n == 1 && path[0] == '/') {
        std::strcpy(path, "/index.html");
    }
    for (uint32_t i = 0; i < g_www_count; ++i) {
        const WwwEntry& e = g_www_index[i];
        if (std::strcmp(e.path, path) != 0) {
            continue;
        }
        const int64_t t0 = esp_timer_get_time();
        httpd_resp_set_type(req, e.ctype);
        httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
        httpd_resp_set_hdr(req, "Cache-Control", "no-store");  // every load is a full one while it is measured
        const esp_err_t err = httpd_resp_send(req, reinterpret_cast<const char*>(g_www + e.offset), e.size);
        const uint32_t us = static_cast<uint32_t>(esp_timer_get_time() - t0);
        if (us > g_static_max_us) {
            g_static_max_us = us;
        }
        if (err == ESP_OK) {
            g_static_files = g_static_files + 1U;
            g_static_bytes = g_static_bytes + e.size;
        }
        return err;
    }
    g_static_404 = g_static_404 + 1U;
    return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "not found");
}

// A moving value for the client to follow: the temperatures rise and the position runs around.
void statusTask(void*)
{
    char text[512];
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        const double t = eventTime();
        const int n = std::snprintf(text, sizeof text,
                                    "{\"jsonrpc\":\"2.0\",\"method\":\"notify_status_update\",\"params\":[{\"extruder\":{\"temperature\":%.1f,\"target\":0.0},"
                                    "\"heater_bed\":{\"temperature\":%.1f,\"target\":0.0},\"toolhead\":{\"position\":[%.2f,%.2f,%.2f,0.0]},"
                                    "\"motion_report\":{\"live_position\":[%.2f,%.2f,%.2f,0.0],\"live_velocity\":%.1f}},%.3f]}",
                                    25.0 + std::fmod(t, 200.0) * 0.5, 25.0 + std::fmod(t, 100.0) * 0.3, std::fmod(t * 3.0, 200.0),
                                    std::fmod(t * 2.0, 200.0), std::fmod(t * 0.5, 50.0), std::fmod(t * 3.0, 200.0), std::fmod(t * 2.0, 200.0),
                                    std::fmod(t * 0.5, 50.0), 40.0, t);
        xSemaphoreTake(g_lock, portMAX_DELAY);
        for (int i = 0; i < MAX_SUB; ++i) {
            if (g_sub[i] < 0) {
                continue;
            }
            if (httpd_ws_get_fd_info(g_server, g_sub[i]) != HTTPD_WS_CLIENT_WEBSOCKET) {
                g_sub[i] = -1;  // the client went away
                continue;
            }
            httpd_ws_frame_t frame{};
            frame.type = HTTPD_WS_TYPE_TEXT;
            frame.payload = reinterpret_cast<uint8_t*>(text);
            frame.len = static_cast<size_t>(n);
            if (httpd_ws_send_frame_async(g_server, g_sub[i], &frame) == ESP_OK) {
                g_status_sent = g_status_sent + 1U;
            } else {
                g_send_errors = g_send_errors + 1U;
            }
        }
        xSemaphoreGive(g_lock);
    }
}

int countClients(int* websockets)
{
    size_t n = 8;
    int fds[8];
    *websockets = 0;
    if (httpd_get_client_list(g_server, &n, fds) != ESP_OK) {
        return -1;
    }
    for (size_t i = 0; i < n; ++i) {
        if (httpd_ws_get_fd_info(g_server, fds[i]) == HTTPD_WS_CLIENT_WEBSOCKET) {
            *websockets += 1;
        }
    }
    return static_cast<int>(n);
}

void statsTask(void*)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        int ws = 0;
        const int open = countClients(&ws);
        std::printf("MR %6.1f s | sockets %d, websockets %d | internal free %u B, largest %u B, lowest %u B | rpc %u, unknown %u (%s), "
                    "frames out %u, status pushes %u, send errors %u, bad json %u, longest request %u us | www files %u, %u B, longest send %u us, 404 %u\n",
                    eventTime(), open, ws, static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
                    static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)),
                    static_cast<unsigned>(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL)), static_cast<unsigned>(g_rpc),
                    static_cast<unsigned>(g_unknown), g_last_unknown, static_cast<unsigned>(g_frames_out), static_cast<unsigned>(g_status_sent),
                    static_cast<unsigned>(g_send_errors), static_cast<unsigned>(g_bad_json), static_cast<unsigned>(g_max_rpc_us),
                    static_cast<unsigned>(g_static_files), static_cast<unsigned>(g_static_bytes), static_cast<unsigned>(g_static_max_us),
                    static_cast<unsigned>(g_static_404));
        std::fflush(stdout);
    }
}

}  // namespace

void moonrakerRegister(httpd_handle_t server)
{
    g_server = server;
    g_lock = xSemaphoreCreateMutex();
    const esp_partition_t* part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, static_cast<esp_partition_subtype_t>(0x99), "www");
    if (part == nullptr) {
        std::printf("MR: no www partition, only the API is served\n");
    } else {
        const void* mapped = nullptr;
        esp_partition_mmap_handle_t handle = 0;
        if (esp_partition_mmap(part, 0, part->size, ESP_PARTITION_MMAP_DATA, &mapped, &handle) == ESP_OK) {
            const uint8_t* base = static_cast<const uint8_t*>(mapped);
            uint32_t header[4];
            std::memcpy(header, base, sizeof header);
            if (std::memcmp(base, "VWWW", 4) == 0 && header[1] == 1 && header[2] > 0 && header[2] < 1024) {
                g_www = base;
                g_www_count = header[2];
                g_www_index = reinterpret_cast<const WwwEntry*>(base + 16);
                std::printf("MR: www partition %u KB mapped, %u files\n", static_cast<unsigned>(part->size / 1024U), static_cast<unsigned>(g_www_count));
            } else {
                std::printf("MR: the www partition holds no packed image (first bytes %02X%02X%02X%02X)\n", base[0], base[1], base[2], base[3]);
            }
        } else {
            std::printf("MR: the www partition could not be mapped\n");
        }
    }
    httpd_uri_t ws{};
    ws.uri = "/websocket";
    ws.method = HTTP_GET;
    ws.handler = wsHandler;
    ws.is_websocket = true;
    httpd_register_uri_handler(server, &ws);
    // Experiment 3 registers its load page at the exact address "/", which wins over the catch-all below: the interface
    // would not be served at the root. Not run on the board yet (the run reported was served at /index.html).
    httpd_unregister_uri_handler(server, "/", HTTP_GET);
    httpd_uri_t any{};
    any.uri = "/*";
    any.method = HTTP_GET;
    any.handler = wwwHandler;
    httpd_register_uri_handler(server, &any);
    xTaskCreatePinnedToCore(statusTask, "mr_status", 4096, nullptr, 4, nullptr, 0);
    xTaskCreatePinnedToCore(statsTask, "mr_stats", 4096, nullptr, 3, nullptr, 0);
}
