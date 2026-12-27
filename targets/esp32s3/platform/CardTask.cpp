#include "CardTask.hpp"

#include <cstdio>

#include "esp_heap_caps.h"
#include "esp_timer.h"

namespace vertex::platform
{
namespace
{

constexpr UBaseType_t PRIORITY = 4; // below the reader of a job
// Receives or sends in a row that time out before a transfer is given up, at 1 s each.
constexpr int PATIENCE = 10;

core::Tick tickNow()
{
    return core::Tick(static_cast<uint64_t>(esp_timer_get_time()) * 2U);
}

const char* statusLine(int status)
{
    switch (status) {
    case 201:
        return "201 Created";
    case 403:
        return "403 Forbidden";
    case 500:
        return "500 Internal Server Error";
    default:
        return "400 Bad Request";
    }
}

} // namespace

core::Status CardTask::init()
{
    reply_ = static_cast<char*>(heap_caps_malloc(REPLY, MALLOC_CAP_SPIRAM));
    receive_ = static_cast<uint8_t*>(heap_caps_malloc(RECEIVE, MALLOC_CAP_SPIRAM));
    work_ = xQueueCreate(1 + TRANSFERS, sizeof(Work)); // a call and the transfers
    if (reply_ == nullptr || receive_ == nullptr || work_ == nullptr ||
        store_.init() != core::Status::Ok) {
        return core::Status::IoError;
    }
    return xTaskCreatePinnedToCore(task, "card", STACK, this, PRIORITY, &handle_, 1) == pdPASS
               ? core::Status::Ok
               : core::Status::IoError;
}

bool CardTask::request(const web::FileCall& call)
{
    // Without its memory there is no task: the calls stay queued and then answer busy.
    if (handle_ == nullptr || calling_) {
        return false;
    }
    call_ = call;
    const Work work{nullptr};
    // Ahead of a transfer that waits, where runWaiting() looks.
    calling_ = xQueueSendToFront(work_, &work, 0) == pdTRUE;
    return calling_;
}

bool CardTask::transfer(httpd_req_t* request)
{
    if (handle_ == nullptr) {
        return false;
    }
    const Work work{request};
    if (transfers_.fetch_add(1, std::memory_order_acq_rel) < TRANSFERS &&
        xQueueSend(work_, &work, 0) == pdTRUE) {
        return true;
    }
    transfers_.fetch_sub(1, std::memory_order_acq_rel);
    return false;
}

bool CardTask::done(web::FileDone& out)
{
    if (told_ || !ready_.load(std::memory_order_acquire)) {
        return false;
    }
    told_ = true;
    out = {client_, reply_, notice_, reply_[0] == '\0' ? upload_.toPrint() : ""};
    return true;
}

void CardTask::release()
{
    if (reply_[0] != '\0') {
        calling_ = false;
    }
    told_ = false;
    ready_.store(false, std::memory_order_release);
    xTaskNotifyGive(handle_);
}

void CardTask::publish(uint8_t client)
{
    client_ = client;
    ready_.store(true, std::memory_order_release);
    while (ready_.load(std::memory_order_acquire)) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

void CardTask::task(void* self)
{
    static_cast<CardTask*>(self)->run();
}

void CardTask::run()
{
    Work work{};
    for (;;) {
        if (xQueueReceive(work_, &work, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (work.transfer == nullptr) {
            runCall();
        } else if (work.transfer->method == HTTP_GET) {
            send(work.transfer);
        } else {
            receive(work.transfer);
        }
    }
}

void CardTask::runCall()
{
    web::runFileCall(store_, call_, machine_.jobFlag(), reply_, REPLY, notice_, sizeof notice_);
    publish(call_.client);
}

// Listing goes on during a transfer, a long one included.
void CardTask::runWaiting()
{
    Work work{};
    if (xQueuePeek(work_, &work, 0) == pdTRUE && work.transfer == nullptr &&
        xQueueReceive(work_, &work, 0) == pdTRUE) {
        runCall();
    }
}

bool CardTask::keepsPace(size_t bytes)
{
    return pace_.keeps(tickNow(), bytes);
}

// Core 0 carries what this passes: unheld, it has no time to spare (#312).
void CardTask::hold(size_t bytes)
{
    const uint64_t ticks = pace_.holdFor(tickNow(), bytes).count();
    vTaskDelay(pdMS_TO_TICKS(static_cast<uint32_t>(ticks / 2000U)));
}

void CardTask::allowOrigin(httpd_req_t* request)
{
    if (httpd_req_get_hdr_value_str(request, "Origin", origin_, sizeof origin_) == ESP_OK) {
        (void)httpd_resp_set_hdr(request, "Access-Control-Allow-Origin", origin_);
    }
}

// The body is read to its end even when refused: a browser does not read an answer before that.
void CardTask::receive(httpd_req_t* request)
{
    type_[0] = '\0';
    (void)httpd_req_get_hdr_value_str(request, "Content-Type", type_, sizeof type_);
    const bool multipart = upload_.begin(type_);
    if (!multipart) {
        upload_.refuse(400, "not an upload");
    }
    pace_.begin();
    size_t left = request->content_len;
    int quiet = 0;
    while (left != 0) {
        runWaiting();
        if (machine_.jobActive()) {
            upload_.refuse(403, "a job is running");
        }
        const int got = httpd_req_recv(request, reinterpret_cast<char*>(receive_),
                                       left < RECEIVE ? left : RECEIVE);
        if (got == HTTPD_SOCK_ERR_TIMEOUT && ++quiet < PATIENCE) {
            continue;
        }
        if (got <= 0) {
            upload_.refuse(400, "upload cut");
            break;
        }
        quiet = 0;
        left -= static_cast<size_t>(got);
        (void)upload_.feed(receive_, static_cast<size_t>(got));
        if (!keepsPace(static_cast<size_t>(got))) {
            upload_.refuse(400, "upload too slow");
            break;
        }
        hold(static_cast<size_t>(got));
    }

    // A job may have started during the last wait: its file is not to be replaced under it.
    if (machine_.jobActive()) {
        upload_.refuse(403, "a job is running");
    }
    // reply_ and notice_ are free: a call runs in this task, and publish() waits for the last.
    const int status = upload_.finish(reply_, REPLY, notice_, sizeof notice_);
    (void)httpd_resp_set_status(request, statusLine(status));
    (void)httpd_resp_set_type(request, "application/json");
    allowOrigin(request);
    (void)httpd_resp_sendstr(request, reply_);
    // What is left of a body that was not read is not the next request.
    if (left != 0) {
        (void)httpd_sess_trigger_close(request->handle, httpd_req_to_sockfd(request));
    }
    (void)httpd_req_async_handler_complete(request);
    transfers_.fetch_sub(1, std::memory_order_acq_rel);
    if (notice_[0] != '\0') {
        reply_[0] = '\0';
        publish(0);
    }
}

bool CardTask::sendAll(httpd_req_t* request, const char* data, size_t length)
{
    int quiet = 0;
    while (length != 0) {
        const int sent = httpd_send(request, data, length);
        if (sent == HTTPD_SOCK_ERR_TIMEOUT && ++quiet < PATIENCE) {
            continue;
        }
        if (sent <= 0 || !keepsPace(static_cast<size_t>(sent))) {
            return false;
        }
        quiet = 0;
        data += sent;
        length -= static_cast<size_t>(sent);
    }
    return true;
}

// The header is written here: the server sends a file in pieces only without its size, and the
// browser then shows no progress and takes a cut file for a whole one.
void CardTask::sendFile(httpd_req_t* request, uint32_t size)
{
    const bool origin =
        httpd_req_get_hdr_value_str(request, "Origin", origin_, sizeof origin_) == ESP_OK;
    const int length = std::snprintf(
        reply_, REPLY,
        "HTTP/1.1 200 OK\r\nContent-Type: application/octet-stream\r\nContent-Length: %lu\r\n"
        "Content-Disposition: attachment\r\nCache-Control: no-cache\r\n%s%s%s\r\n",
        static_cast<unsigned long>(size), origin ? "Access-Control-Allow-Origin: " : "",
        origin ? origin_ : "", origin ? "\r\n" : "");
    pace_.begin();
    bool sent = sendAll(request, reply_, static_cast<size_t>(length));
    while (sent && size != 0) {
        runWaiting();
        size_t got = 0;
        sent =
            store_.readFile(receive_, size < RECEIVE ? size : RECEIVE, got) == core::Status::Ok &&
            got != 0 && sendAll(request, reinterpret_cast<const char*>(receive_), got);
        hold(got);
        size -= static_cast<uint32_t>(got);
    }
    // Closed short of its size, the browser knows that the file is not whole.
    if (!sent) {
        (void)httpd_sess_trigger_close(request->handle, httpd_req_to_sockfd(request));
    }
}

void CardTask::send(httpd_req_t* request)
{
    char path[gcode::PATH_CAPACITY];
    uint32_t size = 0;
    if (web::downloadPath(request->uri, path) && store_.openFile(path, size) == core::Status::Ok) {
        sendFile(request, size);
        store_.closeFile();
    } else {
        allowOrigin(request);
        (void)httpd_resp_set_status(request, "404 Not Found");
        (void)httpd_resp_sendstr(request, "file not found");
    }
    (void)httpd_req_async_handler_complete(request);
    transfers_.fetch_sub(1, std::memory_order_acq_rel);
}

} // namespace vertex::platform
