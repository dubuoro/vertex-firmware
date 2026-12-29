#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/Tick.hpp"
#include "vertex/gcode/Parser.hpp"
#include "vertex/web/CardFiles.hpp"
#include "vertex/web/IMachine.hpp"
#include "vertex/web/Json.hpp"
#include "vertex/web/Settings.hpp"

namespace vertex::web
{

// The subset of Moonraker's JSON-RPC that Mainsail needs, for two clients that share the console of
// the web: it takes the text of a WebSocket message and writes the answers into a fixed buffer. It
// knows no socket.
class Session
{
  public:
    static constexpr size_t REPLY = 6144; // the whole status with a mesh of 7x7
    static constexpr size_t SCRIPT = 512;
    static constexpr size_t LINE = 96; // the longest line the board takes
    static constexpr uint8_t CLIENTS = 2;

    static constexpr uint8_t FILE_QUEUE = 64; // Mainsail asks for every folder at once

    // `queue` holds the file calls that wait: 17 KB, which the board takes from its PSRAM.
    Session(IMachine& machine, IFiles& files, FileCall (&queue)[FILE_QUEUE], Settings& settings)
        : machine_(machine), files_(files), queue_(queue), settings_(settings)
    {
    }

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
    // Queues a call on the files of the card, answered when the card task has done it.
    // False when `method` is none.
    bool file(Writer& out, const char* id, const char* method, int params, bool batched);
    // server.database.*; false for another method or namespace, which result() answers.
    bool database(Writer& out, const char* id, const char* method, int params, bool batched);
    // Hands the settings to the card task once they rest and no job runs.
    void saveSettings(core::JobState job);
    void pumpFiles();
    void serveFiles(ISink& sink);
    // Hands over the next line; false when the script has none left.
    bool submitNext(ISink& sink);
    void drain(ISink& sink);
    // Tells the subscribers that the board shut down or came back.
    void notifyState(ISink& sink);
    void take(const char* line, ISink& sink);
    void finishScript(ISink& sink, const char* error);
    // `whole` with the parts that never change, as the answer to a client that asks.
    void writeStatus(Writer& out, uint32_t objects, bool whole);
    uint32_t objectsOf(int params) const;
    void writeTime(Writer& out) const;
    // A line of the console, to one client or to all of them.
    void notifyResponse(ISink& sink, const char* line);
    void notifyResponse(ISink& sink, uint8_t client, const char* line);
    void send(const Writer& out, ISink& sink, uint8_t client);

    IMachine& machine_;
    IFiles& files_;
    FileCall (&queue_)[FILE_QUEUE];
    uint8_t queued_ = 0;
    bool calling_ = false; // a call is under way in the card task
    uint8_t caller_ = 0;   // the client of that call
    bool forget_ = false;  // which has gone
    Settings& settings_;
    core::Tick save_at_{};
    bool dirty_ = false;       // a change is not yet saved
    bool saving_ = false;      // the call under way is a save
    bool save_failed_ = false; // as the last one did: told once
    Reader reader_;
    core::Tick now_{};
    core::Tick next_push_[CLIENTS] = {};
    uint32_t subscribed_[CLIENTS] = {}; // one bit for each object
    uint8_t from_ = 0;                  // of the message being answered
    ISink* sink_ = nullptr;             // of the message being answered
    uint8_t owner_ = 0;                 // of the script under way

    // The script under way: the lines not yet handed over, and the call that waits for them.
    char script_[SCRIPT] = {};
    gcode::CommandType sent_ = gcode::CommandType::None; // of the line that waits
    size_t next_ = 0;
    char id_[48] = {}; // room for a UUID with its quotes
    bool running_ = false;
    bool waiting_ = false;      // a line was handed over and is not answered
    bool saved_ = false;        // the script saved the modes and has not restored them
    bool restore_ = false;      // the saved modes are to be restored
    bool busy_ = false;         // a script of this message was refused as busy: the console is told
    bool down_ = false;         // as last told: the board shut down or in error
    ProbeView probe_{};         // as last seen: a change is pushed at once
    uint8_t mesh_revision_ = 0; // as last seen
    bool mesh_due_[CLIENTS] = {}; // a change to push
    uint8_t unowned_ = 0;         // answers still to come that no script waits for

    char reply_[REPLY] = {};
};

} // namespace vertex::web
