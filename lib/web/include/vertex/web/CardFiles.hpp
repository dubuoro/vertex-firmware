#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/hal/ICardStore.hpp"

namespace vertex::web
{

class Writer;

// A call of Mainsail on the files of the card, answered by the task that may wait for it.
struct FileCall
{
    enum class Kind : uint8_t { List, MakeDir };
    Kind kind = Kind::List;
    uint8_t client = 0;
    char id[48] = {};    // of the JSON-RPC request, as written
    char path[104] = {}; // as Moonraker names it: "gcodes" and the path on the card
};

// The whole JSON-RPC response into `reply`, and into `notice` the notification for every client,
// or "". Every change is refused while a job runs.
void runFileCall(hal::ICardStore& card, const FileCall& call, bool job_active, char* reply,
                 size_t reply_size, char* notice, size_t notice_size);

// The item of a file or folder of the root "gcodes" and what was done to it, for an answer and a
// notification.
void writeFileChange(Writer& out, const char* action, const char* path, uint32_t size);
void writeFileNotice(char* out, size_t capacity, const char* action, const char* path,
                     uint32_t size);

} // namespace vertex::web
