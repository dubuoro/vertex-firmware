#include "CardTask.hpp"

#include "esp_heap_caps.h"
#include "esp_timer.h"

namespace vertex::platform
{
namespace
{

constexpr UBaseType_t PRIORITY = 4; // below the reader of a job
// Receives in a row that time out before the upload is given up, at 1 s each.
constexpr int PATIENCE = 10;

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
    work_ = xQueueCreate(1 + UPLOADS, sizeof(Work)); // a call and the uploads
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
    // Ahead of an upload that waits, where runWaiting() looks.
    calling_ = xQueueSendToFront(work_, &work, 0) == pdTRUE;
    return calling_;
}

bool CardTask::upload(httpd_req_t* request)
{
    if (handle_ == nullptr) {
        return false;
    }
    const Work work{request};
    if (uploads_.fetch_add(1, std::memory_order_acq_rel) < UPLOADS &&
        xQueueSend(work_, &work, 0) == pdTRUE) {
        return true;
    }
    uploads_.fetch_sub(1, std::memory_order_acq_rel);
    return false;
}

bool CardTask::done(web::FileDone& out)
{
    if (told_ || !ready_.load(std::memory_order_acquire)) {
        return false;
    }
    told_ = true;
    out = {client_, reply_, notice_};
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
        if (work.upload != nullptr) {
            serve(work.upload);
            continue;
        }
        runCall();
    }
}

void CardTask::runCall()
{
    web::runFileCall(store_, call_, machine_.jobFlag(), reply_, REPLY, notice_, sizeof notice_);
    publish(call_.client);
}

// Listing goes on during an upload, a long one included.
void CardTask::runWaiting()
{
    Work work{};
    if (xQueuePeek(work_, &work, 0) == pdTRUE && work.upload == nullptr &&
        xQueueReceive(work_, &work, 0) == pdTRUE) {
        runCall();
    }
}

// The body is read to its end even when refused: a browser does not read an answer before that.
void CardTask::serve(httpd_req_t* request)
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
        const core::Tick now(static_cast<uint64_t>(esp_timer_get_time()) * 2U);
        if (!pace_.keeps(now, static_cast<size_t>(got))) {
            upload_.refuse(400, "upload too slow");
            break;
        }
        // Core 0 receives what this asks for: unheld, it has no time to spare (#312).
        const auto hold_ms = pace_.holdFor(now, static_cast<size_t>(got)).count() / 2000;
        vTaskDelay(pdMS_TO_TICKS(static_cast<uint32_t>(hold_ms)));
    }

    // A job may have started during the last wait: its file is not to be replaced under it.
    if (machine_.jobActive()) {
        upload_.refuse(403, "a job is running");
    }
    // reply_ and notice_ are free: a call runs in this task, and publish() waits for the last.
    const int status = upload_.finish(reply_, REPLY, notice_, sizeof notice_);
    (void)httpd_resp_set_status(request, statusLine(status));
    (void)httpd_resp_set_type(request, "application/json");
    if (httpd_req_get_hdr_value_str(request, "Origin", origin_, sizeof origin_) == ESP_OK) {
        (void)httpd_resp_set_hdr(request, "Access-Control-Allow-Origin", origin_);
    }
    (void)httpd_resp_sendstr(request, reply_);
    // What is left of a body that was not read is not the next request.
    if (left != 0) {
        (void)httpd_sess_trigger_close(request->handle, httpd_req_to_sockfd(request));
    }
    (void)httpd_req_async_handler_complete(request);
    uploads_.fetch_sub(1, std::memory_order_acq_rel);
    if (notice_[0] != '\0') {
        reply_[0] = '\0';
        publish(0);
    }
}

} // namespace vertex::platform
