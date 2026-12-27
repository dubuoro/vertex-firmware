#include "vertex/web/Upload.hpp"

#include <cstring>

#include "vertex/web/CardFiles.hpp"
#include "vertex/web/Json.hpp"

namespace vertex::web
{

namespace
{

// Where `wanted` starts in `data`, or `length`.
size_t find(const char* data, size_t length, const char* wanted, size_t size)
{
    for (size_t i = 0; i + size <= length; ++i) {
        if (std::memcmp(data + i, wanted, size) == 0) {
            return i;
        }
    }
    return length;
}

// The value of `key="..."` in the headers of a part; false when it is not there or does not fit.
bool quoted(const char* data, size_t length, const char* key, char* out, size_t capacity,
            bool& present)
{
    const size_t size = std::strlen(key);
    size_t at = find(data, length, key, size);
    present = at != length;
    if (!present) {
        return false;
    }
    size_t taken = 0;
    for (at += size; at < length && data[at] != '"'; ++at) {
        if (taken + 1 >= capacity || data[at] == '\0') {
            return false;
        }
        out[taken++] = data[at];
    }
    out[taken] = '\0';
    return at < length;
}

} // namespace

bool Upload::begin(const char* content_type)
{
    store_.discard(); // of one that was never finished
    held_ = 0;
    state_ = State::Preamble;
    part_ = Part::Other;
    name_[0] = '\0';
    path_[0] = '\0';
    root_[0] = '\0';
    size_ = 0;
    pacing_ = false;
    due_ = {};
    filed_ = false;
    status_ = 0;
    const char* boundary = std::strstr(content_type, "boundary=");
    if (std::strncmp(content_type, "multipart/form-data", 19) != 0 || boundary == nullptr) {
        return false;
    }
    boundary += 9;
    const bool in_quotes = *boundary == '"';
    boundary += in_quotes ? 1 : 0;
    const size_t length = std::strcspn(boundary, in_quotes ? "\"" : "; ");
    if (length == 0 || length > BOUNDARY) {
        return false;
    }
    std::memcpy(delimiter_, "\r\n--", 4);
    std::memcpy(delimiter_ + 4, boundary, length);
    delimiter_length_ = length + 4;
    // The first boundary has no line end before it.
    std::memcpy(buffer_, "\r\n", 2);
    held_ = 2;
    return true;
}

bool Upload::keepsPace(core::Tick now, size_t received)
{
    constexpr uint64_t WINDOW = 20'000'000; // 10 s of 0.5 us ticks
    constexpr size_t LEAST = 10240;
    if (!pacing_) {
        pacing_ = true;
        window_ = now;
        arrived_ = 0;
    }
    arrived_ += received;
    if (now.count() - window_.count() < WINDOW) {
        return true;
    }
    if (arrived_ < LEAST) {
        refuse(400, "upload too slow");
        return false;
    }
    window_ = now;
    arrived_ = 0;
    return true;
}

core::Ticks Upload::holdFor(core::Tick now, size_t received)
{
    constexpr uint64_t SECOND = 2'000'000; // 0.5 us ticks
    const uint64_t cost = static_cast<uint64_t>(received) * SECOND / RATE;
    // The time spent on a piece is part of its cost. After a stall one piece is owed nothing, no
    // more: no burst to catch up.
    const core::Tick floor(now.count() > cost ? now.count() - cost : 0U);
    const core::Tick from = due_ < floor ? floor : due_;
    due_ = core::Tick(from.count() + cost);
    return now < due_ ? due_ - now : core::Ticks{};
}

void Upload::refuse(int status, const char* message)
{
    if (status_ == 0) {
        status_ = status;
        message_ = message;
        store_.discard();
    }
}

void Upload::consume(size_t length)
{
    held_ -= length;
    std::memmove(buffer_, buffer_ + length, held_);
}

bool Upload::feed(const uint8_t* data, size_t length)
{
    while (status_ == 0 && length != 0) {
        const size_t room = BUFFER - held_;
        const size_t taken = length < room ? length : room;
        std::memcpy(buffer_ + held_, data, taken);
        held_ += taken;
        data += taken;
        length -= taken;
        while (status_ == 0 && step()) {
        }
        if (held_ == BUFFER) {
            refuse(400, "bad upload");
        }
    }
    return status_ == 0;
}

bool Upload::step()
{
    switch (state_) {
    case State::Preamble:
    case State::Body: {
        const size_t at = find(buffer_, held_, delimiter_, delimiter_length_);
        // With no delimiter yet, its start may be at the end of what is held.
        const size_t keep = delimiter_length_ - 1;
        const size_t plain = at != held_ ? at : (held_ > keep ? held_ - keep : 0);
        if (state_ == State::Body) {
            body(buffer_, plain);
        }
        if (at == held_) {
            consume(plain);
            return false;
        }
        consume(at + delimiter_length_);
        state_ = State::Delimiter;
        return true;
    }
    case State::Delimiter:
        if (held_ < 2) {
            return false;
        }
        if (std::memcmp(buffer_, "--", 2) == 0) {
            state_ = State::Epilogue;
        } else if (std::memcmp(buffer_, "\r\n", 2) == 0) {
            state_ = State::Headers;
        } else {
            refuse(400, "bad upload");
            return false;
        }
        // The line end stays before headers, so that a part with none still ends in two.
        consume(state_ == State::Headers ? 0 : 2);
        return true;
    case State::Headers: {
        const size_t at = find(buffer_, held_, "\r\n\r\n", 4);
        if (at == held_) {
            return false;
        }
        headers(at);
        consume(at + 4);
        state_ = State::Body;
        return true;
    }
    case State::Epilogue:
        consume(held_);
        return false;
    }
    return false;
}

void Upload::headers(size_t length)
{
    char field[8] = {};
    bool present = false;
    part_ = Part::Other;
    if (!quoted(buffer_, length, " name=\"", field, sizeof field, present)) {
        return;
    }
    if (std::strcmp(field, "root") == 0) {
        part_ = Part::Root;
    } else if (std::strcmp(field, "path") == 0) {
        part_ = Part::Path;
    } else if (std::strcmp(field, "file") == 0 && !filed_) {
        if (!quoted(buffer_, length, "filename=\"", name_, sizeof name_, present)) {
            refuse(400, "bad filename");
        } else if (store_.create() != core::Status::Ok) {
            refuse(500, "card write failed");
        } else {
            part_ = Part::File;
            filed_ = true;
        }
    }
}

void Upload::body(const char* data, size_t length)
{
    if (length == 0) {
        return;
    }
    if (part_ == Part::File) {
        if (store_.write(reinterpret_cast<const uint8_t*>(data), length) != core::Status::Ok) {
            refuse(500, "card write failed");
        }
        size_ += static_cast<uint32_t>(length);
        return;
    }
    if (part_ == Part::Other) {
        return;
    }
    char* field = part_ == Part::Root ? root_ : path_;
    const size_t capacity = part_ == Part::Root ? sizeof root_ : sizeof path_;
    const size_t used = std::strlen(field);
    if (used + length >= capacity || std::memchr(data, 0, length) != nullptr) {
        refuse(400, "bad path");
        return;
    }
    std::memcpy(field + used, data, length);
    field[used + length] = '\0';
}

int Upload::finish(char* reply, size_t reply_size, char* notice, size_t notice_size)
{
    notice[0] = '\0';
    char full[2 * gcode::PATH_CAPACITY] = {};
    if (status_ == 0 && (state_ != State::Epilogue || !filed_)) {
        refuse(400, "upload cut");
    }
    if (status_ == 0) {
        const char* folder = path_[0] == '/' ? path_ + 1 : path_;
        size_t length = std::strlen(folder);
        length -= length != 0 && folder[length - 1] == '/' ? 1 : 0;
        std::memcpy(full, folder, length);
        if (length != 0) {
            full[length++] = '/';
        }
        std::memcpy(full + length, name_, std::strlen(name_) + 1);
        // A name that starts with a point is not listed, and the temporary file is one.
        if ((root_[0] != '\0' && std::strcmp(root_, "gcodes") != 0) || name_[0] == '.' ||
            std::strchr(name_, '/') != nullptr || !gcode::validPath(full)) {
            refuse(400, "bad filename, or a path over 95 characters");
        } else if (store_.commit(full) != core::Status::Ok) {
            refuse(500, "file not saved");
        }
    }
    Writer out(reply, reply_size);
    if (status_ != 0) {
        out.raw("{\"error\":{\"code\":");
        out.integer(static_cast<unsigned>(status_));
        out.raw(",\"message\":");
        out.text(message_);
        out.raw("}}");
        return status_;
    }
    out.raw("{");
    writeFileChange(out, "create_file", full, size_);
    out.raw(",\"print_started\":false,\"print_queued\":false}");
    writeFileNotice(notice, notice_size, "create_file", full, size_);
    return 201;
}

} // namespace vertex::web
