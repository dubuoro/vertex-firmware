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
#include "vertex/web/Catalog.hpp"
#include "vertex/web/Pace.hpp"
#include "vertex/web/Upload.hpp"

namespace vertex::platform
{

// The task that does what the web asks of the card, file calls, uploads and downloads, so that the
// server task waits for none. One instance.
class CardTask final : public web::IFiles
{
  public:
    // One served and the others waiting: a browser asks for six pictures at once.
    static constexpr uint8_t TRANSFERS = 6;

    explicit CardTask(const web::Bridge& machine) : machine_(machine) {}

    // Takes its memory and starts the task; at boot.
    [[nodiscard]] core::Status init();

    // The settings as read at boot, for the server to load; empty when there were none.
    const char* settings(size_t& length) const
    {
        length = stored_;
        return settings_;
    }

    // The calls of web::IFiles and transfer() are of the server task.
    bool request(const web::FileCall& call) override;
    bool done(web::FileDone& out) override;
    void release() override;
    // Takes over an upload (POST) or a download (GET), `request` being the copy of the async
    // handler; it waits for those before it, a picture for the piece under way alone. False when
    // too many wait: the request stays the caller's then.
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
    // The header of an answer of `size` bytes; false as sendAll().
    bool sendHeader(httpd_req_t* request, const char* type, uint32_t size);
    void sendFile(httpd_req_t* request, uint32_t size);
    // Between the pieces of another transfer too, whose pace it then counts in.
    void sendPicture(httpd_req_t* request);
    void sendMissing(httpd_req_t* request);
    void complete(httpd_req_t* request);
    // Counts what passed of a transfer; false when it crawls.
    bool keepsPace(size_t bytes);
    // Waits what the rate asks after `bytes`.
    void hold(size_t bytes);
    // Lets the browser read the answer, the page being of another port.
    void allowOrigin(httpd_req_t* request);
    void runCall();
    // Reads a file that the catalog does not know and tells the clients.
    void readNext();
    // Runs a call, or sends a picture, that waits behind the transfer under way.
    void runWaiting();
    // Gives the server task what is in reply_ and notice_, and waits until it has sent it.
    void publish(uint8_t client);

    const web::Bridge& machine_;
    CardStore store_;
    web::Catalog catalog_;
    web::Upload upload_{store_, catalog_};
    web::Pace pace_;
    web::FileCall call_{};
    bool calling_ = false; // of the server task
    bool told_ = false;    // done() was answered and not yet released, of the server task
    std::atomic<uint8_t> transfers_{0};
    std::atomic<bool> ready_{false}; // reply_ and notice_ are the server task's
    uint8_t client_ = 0;
    char* reply_ = nullptr;
    char* settings_ = nullptr; // of a save under way; at boot, what was stored
    size_t stored_ = 0;
    uint8_t* receive_ = nullptr;
    char notice_[512] = {};
    char print_[gcode::PATH_CAPACITY] = {}; // told with the notice of an upload, and of no other
    char origin_[64] = {};
    char type_[128] = {};
    QueueHandle_t work_ = nullptr;
    TaskHandle_t handle_ = nullptr;
};

} // namespace vertex::platform
