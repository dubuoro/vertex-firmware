#include "WebServer.hpp"

#include <atomic>
#include <cstdint>
#include <unistd.h>

#include "esp_http_server.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "Network.hpp"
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
constexpr uint8_t CLIENTS = web::Session::CLIENTS;

// The two places of the clients and the one session they share. Every member is of the server task,
// except the flag of the queued poll.
class Server final : public web::ISink
{
  public:
    Server(web::IMachine& machine, const hal::ITickSource& clock) : session_(machine), clock_(clock)
    {
    }

    void send(uint8_t client, const char* message, size_t length) override
    {
        if (fd_[client] < 0 || dead_[client]) {
            return;
        }
        httpd_ws_frame_t frame{};
        frame.type = HTTPD_WS_TYPE_TEXT;
        frame.payload = reinterpret_cast<uint8_t*>(const_cast<char*>(message));
        frame.len = length;
        if (httpd_ws_send_frame_async(handle, fd_[client], &frame) != ESP_OK) {
            // Nothing more is tried: each try could wait the whole timeout. The session hears of
            // it from closed(), outside the call that is sending.
            dead_[client] = true;
            (void)httpd_sess_trigger_close(handle, fd_[client]);
        }
    }

    // A free place, or else that of the client connected the longest, which a lost network may
    // have left behind.
    void opened(int fd)
    {
        closed(fd); // a descriptor used again
        uint8_t place = 0;
        for (uint8_t i = 0; i < CLIENTS; ++i) {
            if (fd_[i] < 0) {
                place = i;
                break;
            }
            if (since_[i] < since_[place]) {
                place = i;
            }
        }
        if (fd_[place] >= 0) {
            (void)httpd_sess_trigger_close(handle, fd_[place]);
            session_.reset(place);
        }
        fd_[place] = fd;
        since_[place] = ++order_;
        dead_[place] = false;
    }

    void closed(int fd)
    {
        for (uint8_t i = 0; i < CLIENTS; ++i) {
            if (fd_[i] == fd) {
                fd_[i] = -1;
                session_.reset(i);
            }
        }
    }

    // False closes the connection.
    bool receive(httpd_req_t* request)
    {
        httpd_ws_frame_t frame{};
        if (httpd_ws_recv_frame(request, &frame, 0) != ESP_OK || frame.len > MESSAGE ||
            frame.type != HTTPD_WS_TYPE_TEXT) {
            return false;
        }
        frame.payload = message_;
        if (frame.len != 0 && httpd_ws_recv_frame(request, &frame, MESSAGE) != ESP_OK) {
            return false;
        }
        const int fd = httpd_req_to_sockfd(request);
        for (uint8_t i = 0; i < CLIENTS; ++i) {
            if (fd_[i] == fd) {
                session_.receive(i, reinterpret_cast<const char*>(message_), frame.len, *this);
                return true;
            }
        }
        return false; // its place was taken
    }

    void poll()
    {
        queued.store(false, std::memory_order_release);
        session_.poll(clock_.now(), *this);
    }

    httpd_handle_t handle = nullptr;
    std::atomic<bool> queued{false};

  private:
    web::Session session_;
    const hal::ITickSource& clock_;
    int fd_[CLIENTS] = {-1, -1};
    uint32_t since_[CLIENTS] = {};
    uint32_t order_ = 0;
    bool dead_[CLIENTS] = {};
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

esp_err_t onOpen(httpd_req_t* request)
{
    serverOf(request->handle).opened(httpd_req_to_sockfd(request));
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

// Static storage: nothing frees it.
void keep(void*) {}

} // namespace

core::Status startWebServer(web::IMachine& machine, const hal::ITickSource& clock)
{
    static Server server(machine, clock);
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
#pragma GCC diagnostic pop
    config.server_port = PORT;
    config.core_id = 0;
    config.task_priority = static_cast<unsigned>(uxTaskPriorityGet(nullptr));
    config.stack_size = 8192;
    config.max_open_sockets = CLIENTS + 1; // the one that takes a place is open before it does
    config.lru_purge_enable = true;
    config.recv_wait_timeout = 1;
    config.send_wait_timeout = 1;
    config.global_user_ctx = &server;
    config.global_user_ctx_free_fn = keep;
    config.close_fn = onClose;

    httpd_uri_t websocket{};
    websocket.uri = "/websocket";
    websocket.method = HTTP_GET;
    websocket.handler = onFrame;
    websocket.is_websocket = true;
    websocket.ws_pre_handshake_cb = checkOrigin;
    websocket.ws_post_handshake_cb = onOpen;

    esp_timer_create_args_t timer_args{};
    timer_args.callback = onTimer;
    timer_args.arg = &server;
    timer_args.name = "web";
    esp_timer_handle_t timer = nullptr;

    const bool started = httpd_start(&server.handle, &config) == ESP_OK &&
                         httpd_register_uri_handler(server.handle, &websocket) == ESP_OK &&
                         esp_timer_create(&timer_args, &timer) == ESP_OK &&
                         esp_timer_start_periodic(timer, POLL_PERIOD_US) == ESP_OK;
    return started ? core::Status::Ok : core::Status::IoError;
}

} // namespace vertex::platform
