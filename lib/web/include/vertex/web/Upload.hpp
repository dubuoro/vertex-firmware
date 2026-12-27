#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/gcode/Parser.hpp"
#include "vertex/hal/ICardStore.hpp"

namespace vertex::web
{

class Catalog;

// The multipart body of an upload of Moonraker, fed in pieces of any size into the card. The file
// comes before its `root` and `path`, so it is written to the temporary file of the card and named
// at finish(). One task, which may block.
class Upload
{
  public:
    // `catalog` forgets the file that an upload replaces.
    Upload(hal::ICardStore& store, Catalog& catalog) : store_(store), catalog_(catalog) {}

    // False when this is not multipart with a boundary of 1 to 70 characters.
    [[nodiscard]] bool begin(const char* content_type);
    // False once the upload is refused; its file is discarded then.
    bool feed(const uint8_t* data, size_t length);
    // A job started, or the connection was cut.
    void refuse(int status, const char* message);
    // Places the file or discards it, writes the body of the HTTP answer and the notification of
    // the clients ("" for none), and returns the status.
    int finish(char* reply, size_t reply_size, char* notice, size_t notice_size);
    // The file to be printed, once finish() placed it and the client asked for it; "" otherwise,
    // and from the second call on: what is told later must not start it again.
    void takePrint(char (&out)[gcode::PATH_CAPACITY]);

  private:
    enum class State : uint8_t { Preamble, Delimiter, Headers, Body, Epilogue };
    enum class Part : uint8_t { Other, File, Root, Path, Print };
    static constexpr size_t BUFFER = 1024; // the longest headers of a part
    static constexpr size_t BOUNDARY = 70; // RFC 2046

    // Takes what it can of buffer_; false when more is needed or the upload is refused.
    bool step();
    void headers(size_t length);
    void body(const char* data, size_t length);
    void consume(size_t length);

    hal::ICardStore& store_;
    Catalog& catalog_;
    char buffer_[BUFFER] = {};
    size_t held_ = 0;
    char delimiter_[BOUNDARY + 5] = {}; // "\r\n--" and the boundary
    size_t delimiter_length_ = 0;
    State state_ = State::Preamble;
    Part part_ = Part::Other;
    char name_[gcode::PATH_CAPACITY] = {};
    char path_[gcode::PATH_CAPACITY] = {};
    char root_[16] = {};
    char print_[8] = {};
    char to_print_[gcode::PATH_CAPACITY] = {};
    uint32_t size_ = 0;
    bool filed_ = false; // the temporary file holds one
    int status_ = 0;     // of a refusal, 0 with none
    const char* message_ = "";
};

} // namespace vertex::web
