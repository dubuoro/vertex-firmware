#include "CardTask.hpp"

#include <cstdio>
#include <cstring>

#include "esp_heap_caps.h"
#include "esp_timer.h"

#include "vertex/web/Settings.hpp"

namespace vertex::platform
{
namespace
{

constexpr UBaseType_t PRIORITY = 4; // below the reader of a job
// Receives or sends in a row that time out before a transfer is given up, at 1 s each.
constexpr int PATIENCE = 10;
// What a picture costs of the rate at the least, 10 a second: a request costs core 0 more than its
// few bytes do. Unheld, pictures and a page loading left it nothing, and the watchdog reset the
// board.
constexpr size_t PICTURE = 15360;
// Between two files read for the catalog, for the clients to ask for what the last one says.
constexpr uint32_t READ_EVERY_MS = 100;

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
    settings_ = static_cast<char*>(heap_caps_malloc(web::Settings::CAPACITY, MALLOC_CAP_SPIRAM));
    auto* const entries = static_cast<web::CatalogEntry*>(
        heap_caps_malloc(web::Catalog::CAPACITY * sizeof(web::CatalogEntry), MALLOC_CAP_SPIRAM));
    // What was received is written before anything else is done, so that its memory is free then.
    catalog_.begin(entries, receive_, RECEIVE);
    work_ = xQueueCreate(1 + TRANSFERS, sizeof(Work)); // a call and the transfers
    if (reply_ == nullptr || receive_ == nullptr || settings_ == nullptr || entries == nullptr ||
        work_ == nullptr || store_.init() != core::Status::Ok) {
        return core::Status::IoError;
    }
    // Before the task, which is then the only one that uses the card.
    stored_ = web::readSettings(store_, settings_, web::Settings::CAPACITY);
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
    if (call.kind == web::FileCall::Kind::Save) {
        std::memcpy(settings_, call.data, call.length);
        call_.data = settings_;
    }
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
        (request->method == HTTP_GET && web::isPicture(request->uri)
             ? xQueueSendToFront(work_, &work, 0)
             : xQueueSend(work_, &work, 0)) == pdTRUE) {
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
    out = {client_, reply_, notice_, print_};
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
        const TickType_t wait =
            catalog_.unknown() == nullptr ? portMAX_DELAY : pdMS_TO_TICKS(READ_EVERY_MS);
        if (xQueueReceive(work_, &work, wait) != pdTRUE) {
            readNext();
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
    web::runFileCall(store_, catalog_, call_, machine_.jobFlag(), reply_, REPLY, notice_,
                     sizeof notice_);
    publish(call_.client);
}

void CardTask::readNext()
{
    if (!machine_.jobActive() && web::readNextFile(store_, catalog_, notice_, sizeof notice_) &&
        notice_[0] != '\0') {
        reply_[0] = '\0';
        publish(0);
    }
}

// Listing and the pictures go on during a transfer, a long one included.
void CardTask::runWaiting()
{
    Work work{};
    const auto first = [&work] {
        return work.transfer == nullptr ||
               (work.transfer->method == HTTP_GET && web::isPicture(work.transfer->uri));
    };
    if (xQueuePeek(work_, &work, 0) != pdTRUE || !first()) {
        return;
    }
    // Something more urgent may have come before it since, and is taken instead.
    if (xQueueReceive(work_, &work, 0) != pdTRUE) {
        return;
    }
    if (work.transfer == nullptr) {
        runCall();
    } else {
        sendPicture(work.transfer);
        pace_.begin(); // a slow client of a picture does not cut the transfer around it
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
    complete(request);
    if (notice_[0] != '\0') {
        reply_[0] = '\0';
        upload_.takePrint(print_);
        publish(0);
        print_[0] = '\0';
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
bool CardTask::sendHeader(httpd_req_t* request, const char* type, uint32_t size)
{
    const bool origin =
        httpd_req_get_hdr_value_str(request, "Origin", origin_, sizeof origin_) == ESP_OK;
    const int length = std::snprintf(
        reply_, REPLY,
        "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %lu\r\n"
        "Cache-Control: no-cache\r\n%s%s%s\r\n",
        type, static_cast<unsigned long>(size), origin ? "Access-Control-Allow-Origin: " : "",
        origin ? origin_ : "", origin ? "\r\n" : "");
    return sendAll(request, reply_, static_cast<size_t>(length));
}

void CardTask::sendFile(httpd_req_t* request, uint32_t size)
{
    bool sent =
        sendHeader(request, "application/octet-stream\r\nContent-Disposition: attachment", size);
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

void CardTask::sendPicture(httpd_req_t* request)
{
    web::PicturePlace place;
    if (!web::findPicture(request->uri, catalog_, place)) {
        sendMissing(request);
        complete(request);
        hold(PICTURE);
        return;
    }
    web::PictureReader reader;
    uint32_t at = place.picture.offset;
    uint32_t left = place.picture.length;
    uint32_t bytes = place.picture.bytes;
    bool sent = sendHeader(request, place.picture.jpg ? "image/jpeg" : "image/png", bytes);
    while (sent && left != 0) {
        size_t got = 0;
        size_t made = 0;
        sent = store_.readAt(place.path, at, receive_, left < RECEIVE ? left : RECEIVE, got) ==
                   core::Status::Ok &&
               got != 0 && reader.decode(receive_, got, receive_, made) && made <= bytes &&
               sendAll(request, reinterpret_cast<const char*>(receive_), made);
        if (sent) {
            hold(got); // what the card gave, more than what was sent
            at += static_cast<uint32_t>(got);
            left -= static_cast<uint32_t>(got);
            bytes -= static_cast<uint32_t>(made);
        }
    }
    if (!sent || bytes != 0) {
        (void)httpd_sess_trigger_close(request->handle, httpd_req_to_sockfd(request));
    }
    complete(request);
    if (place.picture.length < PICTURE) {
        hold(PICTURE - place.picture.length);
    }
}

void CardTask::sendMissing(httpd_req_t* request)
{
    allowOrigin(request);
    (void)httpd_resp_set_status(request, "404 Not Found");
    (void)httpd_resp_sendstr(request, "file not found");
}

void CardTask::complete(httpd_req_t* request)
{
    (void)httpd_req_async_handler_complete(request);
    transfers_.fetch_sub(1, std::memory_order_acq_rel);
}

void CardTask::send(httpd_req_t* request)
{
    pace_.begin();
    if (web::isPicture(request->uri)) {
        sendPicture(request);
        return;
    }
    char path[gcode::PATH_CAPACITY];
    uint32_t size = 0;
    if (web::downloadPath(request->uri, path) && store_.openFile(path, size) == core::Status::Ok) {
        sendFile(request, size);
        store_.closeFile();
    } else {
        sendMissing(request);
    }
    complete(request);
}

} // namespace vertex::platform
