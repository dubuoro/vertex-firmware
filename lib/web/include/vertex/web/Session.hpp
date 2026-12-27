#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/Tick.hpp"
#include "vertex/gcode/Parser.hpp"
#include "vertex/web/IMachine.hpp"
#include "vertex/web/Json.hpp"

namespace vertex::web
{

// The subset of Moonraker's JSON-RPC that Mainsail needs, for two clients that share the console of
// the web: it takes the text of a WebSocket message and writes the answers into a fixed buffer. It
// knows no socket.
class Session
{
  public:
    static constexpr size_t REPLY = 4096;
    static constexpr size_t SCRIPT = 512;
    static constexpr size_t LINE = 96; // the longest line the board takes
    static constexpr uint8_t CLIENTS = 2;

    explicit Session(IMachine& machine) : machine_(machine) {}

    // `client` is below CLIENTS, here and in reset().
    void receive(uint8_t client, const char* message, size_t length, ISink& sink);
    // Carries the script under way forward and pushes the status once a second.
    void poll(core::Tick now, ISink& sink);
    // The client went away: what it had not yet handed over is dropped. poll() goes on being
    // called, which restores the modes its script had saved.
    void reset(uint8_t client);

  private:
    void call(Writer& out, int request, bool batched);
    // Writes the result of a method; false when the method is not known.
    bool result(Writer& out, const char* method, int params);
    // Starts a script, or says why not. Its answer is written now or when its lines are answered.
    void script(Writer& out, const char* id, int params, bool batched);
    void run(Writer& out, const char* id, const char (&text)[SCRIPT], bool batched);
    // printer.print.start, which takes the name of a file from the network.
    void print(Writer& out, const char* id, int params, bool batched);
    // Hands over the next line; false when the script has none left.
    bool submitNext(ISink& sink);
    void drain(ISink& sink);
    // Tells the subscribers that the board shut down or came back.
    void notifyState(ISink& sink);
    void take(const char* line, ISink& sink);
    void finishScript(ISink& sink, const char* error);
    void writeStatus(Writer& out, uint32_t objects);
    uint32_t objectsOf(int params) const;
    void writeTime(Writer& out) const;
    // A line of the console, to one client or to all of them.
    void notifyResponse(ISink& sink, const char* line);
    void notifyResponse(ISink& sink, uint8_t client, const char* line);
    void send(const Writer& out, ISink& sink, uint8_t client);

    IMachine& machine_;
    Reader reader_;
    core::Tick now_{};
    core::Tick next_push_[CLIENTS] = {};
    uint32_t subscribed_[CLIENTS] = {}; // one bit for each object
    uint8_t from_ = 0;                  // of the message being answered
    uint8_t owner_ = 0;                 // of the script under way

    // The script under way: the lines not yet handed over, and the call that waits for them.
    char script_[SCRIPT] = {};
    gcode::CommandType sent_ = gcode::CommandType::None; // of the line that waits
    size_t next_ = 0;
    char id_[48] = {}; // room for a UUID with its quotes
    bool running_ = false;
    bool waiting_ = false; // a line was handed over and is not answered
    bool saved_ = false;   // the script saved the modes and has not restored them
    bool restore_ = false; // the saved modes are to be restored
    bool busy_ = false;    // a script of this message was refused as busy: the console is told
    bool down_ = false;    // as last told: the board shut down or in error
    uint8_t unowned_ = 0;  // answers still to come that no script waits for

    char reply_[REPLY] = {};
};

} // namespace vertex::web
