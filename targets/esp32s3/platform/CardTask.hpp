#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "CardStore.hpp"
#include "vertex/web/Bridge.hpp"
#include "vertex/web/CardFiles.hpp"
#include "vertex/web/Pace.hpp"
#include "vertex/web/Upload.hpp"

namespace vertex::platform
{

// The task that does what the web asks of the card, file calls and uploads, so that the server task
// waits for neither. One instance.
class CardTask final : public web::IFiles
{
  public:
    explicit CardTask(const web::Bridge& machine) : machine_(machine) {}

    // Takes its memory and starts the task; at boot.
    [[nodiscard]] core::Status init();

    // The calls of web::IFiles and upload() are of the server task.
    bool request(const web::FileCall& call) override;
    bool done(web::FileDone& out) override;
    void release() override;
    // Takes over an upload, `request` being the copy of the async handler; it waits for the one
    // under way. False when one already waits: the request stays the caller's then.
    [[nodiscard]] bool upload(httpd_req_t* request);

  private:
    static constexpr size_t REPLY = 32768; // a folder of 100 entries with long names
    static constexpr size_t RECEIVE = 8192;
    static constexpr uint32_t STACK = 6144;

    struct Work
    {
        httpd_req_t* upload; // null for the call
    };

    static void task(void* self);
    void run();
    void serve(httpd_req_t* request);
    void runCall();
    // Runs a call that waits behind the upload under way.
    void runWaiting();
    // Gives the server task what is in reply_ and notice_, and waits until it has sent it.
    void publish(uint8_t client);

    const web::Bridge& machine_;
    CardStore store_;
    web::Upload upload_{store_};
    web::Pace pace_;
    web::FileCall call_{};
    bool calling_ = false; // of the server task
    bool told_ = false;    // done() was answered and not yet released, of the server task
    static constexpr uint8_t UPLOADS = 2; // the one served and one that waits
    std::atomic<uint8_t> uploads_{0};
    std::atomic<bool> ready_{false}; // reply_ and notice_ are the server task's
    uint8_t client_ = 0;
    char* reply_ = nullptr;
    uint8_t* receive_ = nullptr;
    char notice_[512] = {};
    char origin_[64] = {};
    char type_[128] = {};
    QueueHandle_t work_ = nullptr;
    TaskHandle_t handle_ = nullptr;
};

} // namespace vertex::platform
