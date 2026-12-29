#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "vertex/gcode/Parser.hpp"
#include "vertex/hal/ICardStore.hpp"
#include "vertex/web/Metadata.hpp"

namespace vertex::web
{

class Catalog;
class Writer;

// A call of Mainsail on the files of the card, answered by the task that may wait for it.
struct FileCall
{
    enum class Kind : uint8_t {
        List,
        Metadata, // what the slicer says of a file
        Metascan, // the same, read again
        MakeDir,
        DeleteFile,
        DeleteDir,
        Move,
        Save, // the settings of Mainsail, answered "ok" or "failed" to no client
    };
    Kind kind = Kind::List;
    uint8_t client = 0;
    char id[48] = {};    // of the JSON-RPC request, as written
    char path[104] = {}; // as Moonraker names it: "gcodes" and the path on the card
    char dest[104] = {}; // of a move, named the same way
    // Of a save: the document, which the taker of the call copies before request() returns.
    const char* data = nullptr;
    uint32_t length = 0;
};

// What the card task has done: the answer of a call, to its client, or "" for an upload; and a
// notification for every client, or ""; and the file of an upload to be printed, or "".
struct FileDone
{
    uint8_t client;
    const char* reply;
    const char* notice;
    const char* print = "";
};

// The files of the card as the session sees them. No call blocks.
class IFiles
{
  public:
    // False while a call is under way.
    [[nodiscard]] virtual bool request(const FileCall& call) = 0;
    // True once for each thing done, whose texts are kept until release().
    [[nodiscard]] virtual bool done(FileDone& out) = 0;
    virtual void release() = 0;

  protected:
    ~IFiles() = default;
};

// The whole JSON-RPC response into `reply`, and into `notice` the notification for every client,
// or "". `catalog` follows what is found and changed. Every change is refused while a job runs,
// which is looked at again at each entry of a folder being deleted.
void runFileCall(hal::ICardStore& card, Catalog& catalog, const FileCall& call,
                 const std::atomic<bool>& job_active, char* reply, size_t reply_size, char* notice,
                 size_t notice_size);

// The stored settings into `out`; 0 when there are none or they are larger than it.
size_t readSettings(hal::ICardStore& card, char* out, size_t capacity);

// Reads one file that the catalog does not know, and writes the notification that makes Mainsail
// ask for what it says, or "" when it says nothing. False when every file is known.
bool readNextFile(hal::ICardStore& card, Catalog& catalog, char* notice, size_t notice_size);

// A picture inside a file.
struct PicturePlace
{
    char path[gcode::PATH_CAPACITY];
    Picture picture;
};
// Whether an address is that of a picture, there or not: the name after ".thumbs/" is one that a
// list or the metadata of a file gave.
bool isPicture(const char* uri);
bool findPicture(const char* uri, const Catalog& catalog, PicturePlace& out);

// The path on the card of the address of a download, "/server/files/gcodes/" and the path, encoded
// as a URL. False when it names no file that is listed.
bool downloadPath(const char* uri, char (&out)[gcode::PATH_CAPACITY]);

// The item of a file or folder of the root "gcodes" and what was done to it, for an answer and a
// notification. `source` is where a move took it from.
void writeFileChange(Writer& out, const char* action, const char* path, uint32_t size,
                     uint32_t modified, const char* source = nullptr);
void writeFileNotice(char* out, size_t capacity, const char* action, const char* path,
                     uint32_t size, uint32_t modified, const char* source = nullptr);

} // namespace vertex::web
