#include "WebServer.hpp"

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <memory>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "Network.hpp"
#include "vertex/web/Clients.hpp"
#include "vertex/web/Expect.hpp"
#include "vertex/web/Origin.hpp"
#include "vertex/web/Session.hpp"

namespace vertex::platform
{
namespace
{

constexpr uint16_t PORT = 7125;
constexpr size_t MESSAGE = 2048; // a longer one closes the connection
constexpr size_t ORIGIN = 64;
constexpr uint64_t POLL_PERIOD_US = 20'000;
// How long a client has to take one message, or half of its frame, before it is closed: the server
// task reads no e-stop meanwhile (#186).
constexpr int64_t SEND_LIMIT_US = 100'000;

using FileQueue = web::FileCall[web::Session::FILE_QUEUE];

// The sockets of the clients and the one session they share. Every member is of the server task,
// except the flag of the queued poll.
class Server final : public web::ISink
{
  public:
    // `document` and `answer` are of web::Settings, and hold what the card task read at boot.
    Server(web::IMachine& machine, CardTask& files, FileQueue& queue, const hal::ITickSource& clock,
           char* document, char* answer)
        : card(files),
          settings_(document, web::Settings::CAPACITY, answer,
                    web::Settings::CAPACITY + web::Settings::ENVELOPE),
          session_(machine, files, queue, settings_), clock_(clock)
    {
        size_t length = 0;
        const char* stored = files.settings(length);
        settings_.load(stored, length);
    }

    void send(uint8_t client, const char* message, size_t length) override
    {
        const int fd = clients_.target(client);
        if (fd < 0) {
            return;
        }
        httpd_ws_frame_t frame{};
        frame.type = HTTPD_WS_TYPE_TEXT;
        frame.payload = reinterpret_cast<uint8_t*>(const_cast<char*>(message));
        frame.len = length;
        if (httpd_ws_send_frame_async(handle, fd, &frame) == ESP_OK) {
            // A client that only listens is in use too: not the one to purge.
            (void)httpd_sess_update_lru_counter(handle, fd);
        } else {
            // The session hears of it from closed(), outside the call that is sending.
            clients_.fail(client);
            (void)httpd_sess_trigger_close(handle, fd);
        }
    }

    void opened(int fd)
    {
        closed(fd); // a descriptor used again
        const web::Clients::Opened place = clients_.open(fd);
        if (place.evicted >= 0) {
            (void)httpd_sess_trigger_close(handle, place.evicted);
            session_.reset(place.place);
        }
    }

    void closed(int fd)
    {
        const int place = clients_.close(fd);
        if (place >= 0) {
            session_.reset(static_cast<uint8_t>(place));
        }
    }

    // False closes the connection.
    bool receive(httpd_req_t* request)
    {
        httpd_ws_frame_t frame{};
        // A PONG, which some clients send as a heartbeat unasked, is read and dropped.
        if (httpd_ws_recv_frame(request, &frame, 0) != ESP_OK || frame.len > MESSAGE ||
            (frame.type != HTTPD_WS_TYPE_TEXT && frame.type != HTTPD_WS_TYPE_PONG)) {
            return false;
        }
        frame.payload = message_;
        if (frame.len != 0 && httpd_ws_recv_frame(request, &frame, MESSAGE) != ESP_OK) {
            return false;
        }
        if (frame.type == HTTPD_WS_TYPE_PONG) {
            return true;
        }
        const int place = clients_.find(httpd_req_to_sockfd(request));
        if (place < 0) {
            return false; // its place was taken
        }
        session_.receive(static_cast<uint8_t>(place), reinterpret_cast<const char*>(message_),
                         frame.len, *this);
        return true;
    }

    void poll()
    {
        queued.store(false, std::memory_order_release);
        session_.poll(clock_.now(), *this);
    }

    httpd_handle_t handle = nullptr;
    TaskHandle_t task = nullptr; // of the server, written once, before the first request
    web::Expect expect;
    CardTask& card;
    std::atomic<bool> queued{false};

  private:
    web::Settings settings_;
    web::Session session_;
    const hal::ITickSource& clock_;
    web::Clients clients_;
    uint8_t message_[MESSAGE] = {};
};

Server& serverOf(httpd_handle_t handle)
{
    return *static_cast<Server*>(httpd_get_global_user_ctx(handle));
}

esp_err_t checkOrigin(httpd_req_t* request)
{
    char origin[ORIGIN] = "";
    const esp_err_t read = httpd_req_get_hdr_value_str(request, "Origin", origin, sizeof origin);
    // One that does not fit is not that of the board.
    if (read != ESP_OK && read != ESP_ERR_NOT_FOUND) {
        return ESP_FAIL;
    }
    return web::originAllowed(origin, networkAddress()) ? ESP_OK : ESP_FAIL;
}

// The page comes from port 80, so the browser asks before it posts and reads the answer only
// when told it may. The server keeps the text of a header by its address: `origin` lives until the
// answer is sent.
void allowOrigin(httpd_req_t* request, char (&origin)[ORIGIN])
{
    if (httpd_req_get_hdr_value_str(request, "Origin", origin, sizeof origin) == ESP_OK) {
        (void)httpd_resp_set_hdr(request, "Access-Control-Allow-Origin", origin);
    }
}

esp_err_t refuseOrigin(httpd_req_t* request)
{
    (void)httpd_resp_set_status(request, "403 Forbidden");
    (void)httpd_resp_send(request, nullptr, 0);
    return ESP_FAIL;
}

esp_err_t onPreflight(httpd_req_t* request)
{
    if (checkOrigin(request) != ESP_OK) {
        return refuseOrigin(request);
    }
    char origin[ORIGIN] = "";
    allowOrigin(request, origin);
    (void)httpd_resp_set_status(request, "204 No Content");
    (void)httpd_resp_set_hdr(request, "Access-Control-Allow-Methods", "POST, OPTIONS");
    (void)httpd_resp_set_hdr(request, "Access-Control-Allow-Headers", "*");
    return httpd_resp_send(request, nullptr, 0);
}

// An upload or a download is carried by the card task, and this one goes on reading the e-stop.
esp_err_t onTransfer(httpd_req_t* request)
{
    if (checkOrigin(request) != ESP_OK) {
        return refuseOrigin(request);
    }
    // No header is set before this: the copy would carry it, pointing into this stack.
    CardTask& card = *static_cast<CardTask*>(request->user_ctx);
    httpd_req_t* kept = nullptr;
    // The copies, one for each picture a browser asks for at once, take the internal RAM under its
    // budget; the server takes them with malloc. What another task takes meanwhile may go to PSRAM
    // too, but for what is small, such as a lock (ADR 0036).
    constexpr size_t SMALL = 128;
    heap_caps_malloc_extmem_enable(SMALL);
    const esp_err_t copied = httpd_req_async_handler_begin(request, &kept);
    heap_caps_malloc_extmem_enable(SIZE_MAX); // internal alone, as before
    if (copied != ESP_OK) {
        return ESP_FAIL;
    }
    if (!card.transfer(kept)) {
        (void)httpd_req_async_handler_complete(kept);
        char origin[ORIGIN] = "";
        allowOrigin(request, origin);
        (void)httpd_resp_set_status(request, "503 Service Unavailable");
        (void)httpd_resp_sendstr(request, "{\"error\":{\"code\":503,\"message\":\"!! busy\"}}");
        return ESP_FAIL; // closes: the body of an upload was not read
    }
    return ESP_OK;
}

// In place of the send of the server, which takes a message sent in part for a whole one and
// blocks for its timeout: this one gives the client SEND_LIMIT_US to take all of it.
int sendNow(httpd_handle_t, int fd, const char* data, size_t length, int)
{
    const int64_t until = esp_timer_get_time() + SEND_LIMIT_US;
    const bool sent = web::sendWhole(
        data, length,
        [fd](const char* at, size_t left) {
            const ssize_t took = ::send(fd, at, left, MSG_DONTWAIT);
            if (took < 0) {
                return errno == EAGAIN || errno == EWOULDBLOCK ? 0 : -1;
            }
            return static_cast<int>(took);
        },
        [until] {
            vTaskDelay(1);
            return esp_timer_get_time() < until;
        });
    return sent ? static_cast<int>(length) : HTTPD_SOCK_ERR_FAIL;
}

// The receive of the server, which does not export it.
int receiveNow(httpd_handle_t, int fd, char* data, size_t length, int flags)
{
    const ssize_t got = ::recv(fd, data, length, flags);
    if (got < 0) {
        return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR ? HTTPD_SOCK_ERR_TIMEOUT
                                                                         : HTTPD_SOCK_ERR_FAIL;
    }
    return static_cast<int>(got);
}

// The server calls no handler before the first byte of a body, so a client that waits for a 100 to
// send it is told here. Untold, curl waits 1 s, as long as the server does before its 408, and no
// e-stop is read meanwhile (#309).
int receiveRequest(httpd_handle_t handle, int fd, char* data, size_t length, int flags)
{
    static constexpr char CONTINUE[] = "HTTP/1.1 100 Continue\r\n\r\n";
    const int got = receiveNow(handle, fd, data, length, flags);
    Server& server = serverOf(handle);
    // The card task reads the bodies through here too, on the other core.
    if (got > 0 && xTaskGetCurrentTaskHandle() == server.task &&
        server.expect.feed(fd, data, static_cast<size_t>(got)) &&
        sendNow(handle, fd, CONTINUE, sizeof CONTINUE - 1, 0) < 0) {
        return HTTPD_SOCK_ERR_FAIL;
    }
    return got;
}

// A connection, before its first request.
esp_err_t onConnect(httpd_handle_t handle, int fd)
{
    Server& server = serverOf(handle);
    if (server.task == nullptr) {
        server.task = xTaskGetCurrentTaskHandle();
    }
    server.expect.begin(fd);
    return httpd_sess_set_recv_override(handle, fd, receiveRequest);
}

esp_err_t onOpen(httpd_req_t* request)
{
    const int fd = httpd_req_to_sockfd(request);
    // No header comes after this one.
    if (httpd_sess_set_send_override(request->handle, fd, sendNow) != ESP_OK ||
        httpd_sess_set_recv_override(request->handle, fd, receiveNow) != ESP_OK) {
        return ESP_FAIL;
    }
    // The server sends a frame in two parts, and the second is held for the acknowledgement of the
    // first: an answer took 59 ms where it takes 7 (#310).
    const int on = 1;
    if (setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof on) != 0) {
        return ESP_FAIL;
    }
    serverOf(request->handle).opened(fd);
    return ESP_OK;
}

esp_err_t onFrame(httpd_req_t* request)
{
    return serverOf(request->handle).receive(request) ? ESP_OK : ESP_FAIL;
}

// With a close function, closing the socket is its duty.
void onClose(httpd_handle_t handle, int fd)
{
    serverOf(handle).closed(fd);
    (void)close(fd);
}

void onPoll(void* context)
{
    static_cast<Server*>(context)->poll();
}

// The timer only asks: the session is touched by the server task. One poll is queued at a time.
void onTimer(void* context)
{
    Server& server = *static_cast<Server*>(context);
    if (!server.queued.exchange(true, std::memory_order_acq_rel) &&
        httpd_queue_work(server.handle, onPoll, &server) != ESP_OK) {
        server.queued.store(false, std::memory_order_release);
    }
}

// The server lives as long as the board: nothing frees it.
void keep(void*) {}

} // namespace

core::Status startWebServer(web::IMachine& machine, CardTask& card, const hal::ITickSource& clock)
{
    static auto* const queue =
        static_cast<FileQueue*>(heap_caps_malloc(sizeof(FileQueue), MALLOC_CAP_SPIRAM));
    // 9 KB, which the internal RAM does not have to spare (resources §3.2).
    static void* const memory =
        heap_caps_aligned_alloc(alignof(Server), sizeof(Server), MALLOC_CAP_SPIRAM);
    static auto* const document =
        static_cast<char*>(heap_caps_malloc(web::Settings::CAPACITY, MALLOC_CAP_SPIRAM));
    static auto* const answer = static_cast<char*>(
        heap_caps_malloc(web::Settings::CAPACITY + web::Settings::ENVELOPE, MALLOC_CAP_SPIRAM));
    if (queue == nullptr || memory == nullptr || document == nullptr || answer == nullptr) {
        return core::Status::IoError;
    }
    static Server& server =
        *new (memory) Server(machine, card, *queue, clock, document, answer);
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
#pragma GCC diagnostic pop
    config.server_port = PORT;
    config.core_id = 0;
    config.task_priority = static_cast<unsigned>(uxTaskPriorityGet(nullptr));
    config.stack_size = 8192;
    config.task_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT; // this task writes no flash
    // The clients, the one that takes a place, which is open before it does, and the transfers. The
    // server purges no request handed to the card task, so with fewer it would purge a client.
    config.max_open_sockets = web::Session::CLIENTS + 1 + CardTask::TRANSFERS;
    config.lru_purge_enable = true;
    config.recv_wait_timeout = 1;
    config.send_wait_timeout = 1;
    config.global_user_ctx = &server;
    config.global_user_ctx_free_fn = keep;
    config.open_fn = onConnect;
    config.close_fn = onClose;
    config.uri_match_fn = httpd_uri_match_wildcard;

    httpd_uri_t websocket{};
    websocket.uri = "/websocket";
    websocket.method = HTTP_GET;
    websocket.handler = onFrame;
    websocket.is_websocket = true;
    websocket.ws_pre_handshake_cb = checkOrigin;
    websocket.ws_post_handshake_cb = onOpen;

    httpd_uri_t preflight{};
    preflight.uri = "/server/files/upload";
    preflight.method = HTTP_OPTIONS;
    preflight.handler = onPreflight;
    httpd_uri_t upload = preflight;
    upload.method = HTTP_POST;
    upload.handler = onTransfer;
    upload.user_ctx = &card;
    httpd_uri_t download = upload;
    download.uri = "/server/files/gcodes/*";
    download.method = HTTP_GET;

    esp_timer_create_args_t timer_args{};
    timer_args.callback = onTimer;
    timer_args.arg = &server;
    timer_args.name = "web";
    esp_timer_handle_t timer = nullptr;

    const bool started = httpd_start(&server.handle, &config) == ESP_OK &&
                         httpd_register_uri_handler(server.handle, &websocket) == ESP_OK &&
                         httpd_register_uri_handler(server.handle, &preflight) == ESP_OK &&
                         httpd_register_uri_handler(server.handle, &upload) == ESP_OK &&
                         httpd_register_uri_handler(server.handle, &download) == ESP_OK &&
                         esp_timer_create(&timer_args, &timer) == ESP_OK &&
                         esp_timer_start_periodic(timer, POLL_PERIOD_US) == ESP_OK;
    return started ? core::Status::Ok : core::Status::IoError;
}

} // namespace vertex::platform
