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

// The task that does what the web asks of the card, file calls, uploads and downloads, so that the
// server task waits for none. One instance.
class CardTask final : public web::IFiles
{
  public:
    explicit CardTask(const web::Bridge& machine) : machine_(machine) {}

    // Takes its memory and starts the task; at boot.
    [[nodiscard]] core::Status init();

    // The calls of web::IFiles and transfer() are of the server task.
    bool request(const web::FileCall& call) override;
    bool done(web::FileDone& out) override;
    void release() override;
    // Takes over an upload (POST) or a download (GET), `request` being the copy of the async
    // handler; it waits for the one under way. False when one already waits: the request stays the
    // caller's then.
    [[nodiscard]] bool transfer(httpd_req_t* request);

  private:
    static constexpr size_t REPLY = 32768; // a folder of 100 entries with long names
    static constexpr size_t RECEIVE = 8192;
    static constexpr uint32_t STACK = 6144;

    struct Work
    {
        httpd_req_t* transfer; // null for the call
    };

    static void task(void* self);
    void run();
    void receive(httpd_req_t* request);
    void send(httpd_req_t* request);
    // False when the client does not take all of it, or crawls.
    bool sendAll(httpd_req_t* request, const char* data, size_t length);
    void sendFile(httpd_req_t* request, uint32_t size);
    // Counts what passed of a transfer; false when it crawls.
    bool keepsPace(size_t bytes);
    // Waits what the rate asks after `bytes`.
    void hold(size_t bytes);
    // Lets the browser read the answer, the page being of another port.
    void allowOrigin(httpd_req_t* request);
    void runCall();
    // Runs a call that waits behind the transfer under way.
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
    static constexpr uint8_t TRANSFERS = 2; // the one served and one that waits
    std::atomic<uint8_t> transfers_{0};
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
